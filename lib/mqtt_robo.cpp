// ============================================================================
// mqtt_robo.cpp -- Cliente MQTT do MiniTrekking
// ----------------------------------------------------------------------------
// Usa o cliente MQTT nativo do lwIP (lwip/apps/mqtt.h), incluído no Pico SDK
// pela biblioteca pico_lwip_mqtt. A pilha roda em segundo plano
// (pico_cyw43_arch_lwip_threadsafe_background); por isso, toda chamada ao lwIP
// feita fora dos callbacks fica entre cyw43_arch_lwip_begin()/end().
//
// Publica : minitrekking/robo1/status      (retido, QoS 1, também é o LWT)
//           minitrekking/robo1/telemetria  (JSON, QoS 0, 5 Hz)
//           minitrekking/robo1/eventos     (texto, QoS 1)
// Assina  : minitrekking/robo1/cmd/#       (QoS 1)
// ============================================================================
#include "mqtt_robo.h"
#include "mqtt_config.h"
#include "shared_data.h"

#include "pico/cyw43_arch.h"
#include "lwip/apps/mqtt.h"
#include "lwip/ip_addr.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static mqtt_client_t *cliente = nullptr;
static volatile bool conectado = false;
static uint32_t ultimo_envio_ms = 0;
static uint32_t ultima_tentativa_ms = 0;

// Buffers da mensagem recebida (preenchidos pelos callbacks do lwIP)
static char topico_rx[96];
static char payload_rx[128];
static uint16_t payload_len = 0;

// ---------------------------------------------------------------------------
// Utilitário: extrai um número de um JSON simples, ex.: {"esq":40,"dir":-30}
// ---------------------------------------------------------------------------
static bool json_numero(const char *json, const char *chave, float *valor) {
    char padrao[24];
    snprintf(padrao, sizeof(padrao), "\"%s\"", chave);
    const char *p = strstr(json, padrao);
    if (!p) return false;
    p = strchr(p + strlen(padrao), ':');
    if (!p) return false;
    *valor = strtof(p + 1, nullptr);
    return true;
}

static int16_t limitar_pwm(float v) {
    if (v > 100.0f) v = 100.0f;
    if (v < -100.0f) v = -100.0f;
    return (int16_t)v;
}

// ---------------------------------------------------------------------------
// Interpretação dos comandos vindos do dashboard
// ---------------------------------------------------------------------------
static void tratar_comando(const char *topico, const char *msg) {
    if (strcmp(topico, TOPICO_CMD_MODO) == 0) {
        if (strstr(msg, "auto"))        modo_global = MODO_AUTO;   // o Core 0 reinicia a varredura
        else if (strstr(msg, "manual")) modo_global = MODO_MANUAL;
        else                            modo_global = MODO_PARADO;
        cmd_pwm_esq = 0;
        cmd_pwm_dir = 0;
    } else if (strcmp(topico, TOPICO_CMD_MOTORES) == 0) {
        float e = 0, d = 0;
        if (json_numero(msg, "esq", &e) && json_numero(msg, "dir", &d)) {
            cmd_pwm_esq = limitar_pwm(e);
            cmd_pwm_dir = limitar_pwm(d);
            cmd_manual_ms = to_ms_since_boot(get_absolute_time());
        }
    } else if (strcmp(topico, TOPICO_CMD_ALVO) == 0) {
        float x, y;
        if (json_numero(msg, "x", &x) && json_numero(msg, "y", &y)) {
            alvo_x_global = x;
            alvo_y_global = y;
            flag_recalcular_rota = true;   // o Core 1 recalcula o A* no próximo ciclo
        }
    }
}

// --- Callbacks de mensagens recebidas (contexto do lwIP) ---
static void cb_inicio_publicacao(void *arg, const char *topic, u32_t tot_len) {
    strncpy(topico_rx, topic, sizeof(topico_rx) - 1);
    topico_rx[sizeof(topico_rx) - 1] = '\0';
    payload_len = 0;
}

static void cb_dados_publicacao(void *arg, const u8_t *data, u16_t len, u8_t flags) {
    uint16_t livre = sizeof(payload_rx) - 1 - payload_len;
    uint16_t n = (len < livre) ? len : livre;
    memcpy(payload_rx + payload_len, data, n);
    payload_len += n;
    if (flags & MQTT_DATA_FLAG_LAST) {
        payload_rx[payload_len] = '\0';
        tratar_comando(topico_rx, payload_rx);
        payload_len = 0;
    }
}

// --- Callback de conexão com o broker ---
static void cb_conexao(mqtt_client_t *c, void *arg, mqtt_connection_status_t status) {
    if (status == MQTT_CONNECT_ACCEPTED) {
        conectado = true;
        // Anuncia que está online (mensagem retida substitui o "offline" do LWT)
        const char *online = "online";
        mqtt_publish(c, TOPICO_STATUS, online, strlen(online), 1, 1, nullptr, nullptr);
        // Assina todos os comandos com um único filtro curinga
        mqtt_set_inpub_callback(c, cb_inicio_publicacao, cb_dados_publicacao, nullptr);
        mqtt_subscribe(c, TOPICO_CMD_FILTRO, 1, nullptr, nullptr);
        printf("[MQTT] Conectado ao broker %s\n", MQTT_BROKER_IP);
    } else {
        conectado = false;
        printf("[MQTT] Conexao encerrada (status %d)\n", (int)status);
    }
}

// ---------------------------------------------------------------------------
// API pública
// ---------------------------------------------------------------------------
static bool wifi_iniciado = false;
static uint32_t ultima_reconexao_wifi_ms = 0;

bool mqtt_robo_wifi_conectar() {
    // O chip CYW43 é inicializado uma única vez; as novas tentativas só repetem a associação
    if (!wifi_iniciado) {
        if (cyw43_arch_init()) return false;
        cyw43_arch_enable_sta_mode();
        wifi_iniciado = true;
    }
    printf("[Wi-Fi] Conectando a %s...\n", WIFI_SSID);
    if (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_SENHA,
                                           CYW43_AUTH_WPA2_AES_PSK, 30000)) {
        printf("[Wi-Fi] Falha na conexao\n");
        return false;
    }
    printf("[Wi-Fi] Conectado\n");
    return true;
}
static void conectar_broker() {
    static mqtt_connect_client_info_t info;
    memset(&info, 0, sizeof(info));
    info.client_id   = MQTT_CLIENT_ID;
    info.keep_alive  = MQTT_KEEPALIVE_S;
    info.will_topic  = TOPICO_STATUS;   // Last Will and Testament
    info.will_msg    = "offline";
    info.will_qos    = 1;
    info.will_retain = 1;

    ip_addr_t ip_broker;
    ipaddr_aton(MQTT_BROKER_IP, &ip_broker);

    cyw43_arch_lwip_begin();
    if (cliente == nullptr) cliente = mqtt_client_new();
    if (cliente != nullptr) {
        mqtt_client_connect(cliente, &ip_broker, MQTT_BROKER_PORTA, cb_conexao, nullptr, &info);
    }
    cyw43_arch_lwip_end();
}

static const char *nome_modo(uint8_t m) {
    return (m == MODO_AUTO) ? "auto" : (m == MODO_MANUAL) ? "manual" : "parado";
}

static void publicar_telemetria(uint32_t agora_ms) {
    // Snapshot consistente dos dados compartilhados
    critical_section_enter_blocking(&cs_estado);
    float x = pos_x_global, y = pos_y_global, yaw = yaw_global;
    critical_section_exit(&cs_estado);

    mutex_enter_blocking(&mutex_sensores);
    uint16_t tof[NUM_TOF];
    for (int i = 0; i < NUM_TOF; i++) tof[i] = dist_tof_global[i];
    float ax = acc_x_global, ay = acc_y_global;
    int32_t pdx = pmw_dx_total_global, pdy = pmw_dy_total_global;
    float px = pmw_x_mm_global, py = pmw_y_mm_global;
    int32_t ee = contagem_esq, ed = contagem_dir;
    uint16_t r = cor_rgbc_global[0], g = cor_rgbc_global[1];
    uint16_t b = cor_rgbc_global[2], c = cor_rgbc_global[3];
    int16_t we = pwm_esq_atual, wd = pwm_dir_atual;
    mutex_exit(&mutex_sensores);

    int32_t rssi = 0;
    cyw43_wifi_get_rssi(&cyw43_state, &rssi);

    static char json[512];
    int n = snprintf(json, sizeof(json),
        "{\"t\":%lu,\"modo\":\"%s\","
        "\"tof\":[%u,%u,%u,%u,%u],"
        "\"imu\":{\"ax\":%.3f,\"ay\":%.3f,\"yaw\":%.1f},"
        "\"pmw\":{\"dx\":%ld,\"dy\":%ld,\"x\":%.1f,\"y\":%.1f},"
        "\"enc\":{\"esq\":%ld,\"dir\":%ld},"
        "\"pose\":{\"x\":%.1f,\"y\":%.1f},"
        "\"cor\":{\"r\":%u,\"g\":%u,\"b\":%u,\"c\":%u},"
        "\"pwm\":{\"esq\":%d,\"dir\":%d},\"rssi\":%ld}",
        (unsigned long)agora_ms, nome_modo(modo_global),
        tof[0], tof[1], tof[2], tof[3], tof[4],
        ax, ay, yaw,
        (long)pdx, (long)pdy, px, py,
        (long)ee, (long)ed,
        x, y,
        r, g, b, c,
        we, wd, (long)rssi);

    if (n > 0 && n < (int)sizeof(json)) {
        cyw43_arch_lwip_begin();
        mqtt_publish(cliente, TOPICO_TELEMETRIA, json, (u16_t)n, 0, 0, nullptr, nullptr);
        cyw43_arch_lwip_end();
    }
}

void mqtt_robo_tarefa(uint32_t agora_ms) {
    // Se o enlace Wi-Fi caiu, pede uma nova associação (a cada 5 s, sem bloquear)
    if (cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) != CYW43_LINK_UP) {
        conectado = false;
        if (agora_ms - ultima_reconexao_wifi_ms >= 5000) {
            ultima_reconexao_wifi_ms = agora_ms;
            cyw43_arch_wifi_connect_async(WIFI_SSID, WIFI_SENHA, CYW43_AUTH_WPA2_AES_PSK);
        }
        return;
    }
    // Reconexão automática ao broker a cada 2 s, se necessário
    if (!conectado) {
        if (agora_ms - ultima_tentativa_ms >= 2000) {
            ultima_tentativa_ms = agora_ms;
            conectar_broker();
        }
        return;
    }
    if (agora_ms - ultimo_envio_ms >= PERIODO_TELEMETRIA_MS) {
        ultimo_envio_ms = agora_ms;
        publicar_telemetria(agora_ms);
    }
}
void mqtt_robo_evento(const char *evento) {
    if (!conectado) return;
    cyw43_arch_lwip_begin();
    mqtt_publish(cliente, TOPICO_EVENTOS, evento, strlen(evento), 1, 0, nullptr, nullptr);
    cyw43_arch_lwip_end();
}

bool mqtt_robo_conectado() { return conectado; }
