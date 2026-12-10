// ============================================================================
// mqtt_robo.cpp -- Cliente MQTT do MiniTrekking (4 sensores VL53L1X)
// ----------------------------------------------------------------------------
// Usa o cliente MQTT nativo do lwIP (lwip/apps/mqtt.h), incluído pela
// biblioteca pico_lwip_mqtt do Pico SDK. A pilha de rede roda em segundo plano
// (pico_cyw43_arch_lwip_threadsafe_background); por isso toda chamada ao lwIP
// feita fora dos callbacks fica entre cyw43_arch_lwip_begin()/end().
//
// Publica : minitrekking/robo1/status      "online"/"offline" (retido, QoS 1, LWT)
//           minitrekking/robo1/telemetria  JSON com os 4 ToF (QoS 0)
//           minitrekking/robo1/eventos     respostas aos comandos (QoS 1)
// Assina  : minitrekking/robo1/cmd/#       periodo, ping, led (QoS 1)
// ============================================================================
#include "mqtt_robo.h"
#include "mqtt_config.h"

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "lwip/apps/mqtt.h"
#include "lwip/ip_addr.h"
#include "lwip/netif.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static mqtt_client_t *cliente = nullptr;
static volatile bool conectado = false;
static bool wifi_link_ok = false;

static uint32_t ultimo_envio_ms = 0;
static uint32_t ultima_tentativa_broker_ms = 0;
static uint32_t ultima_tentativa_wifi_ms = 0;
static uint32_t contador_msgs = 0;

// Comandos recebidos: os callbacks do lwIP só gravam aqui; o laço principal executa
static volatile uint32_t periodo_ms = PERIODO_TELEMETRIA_MS;
static volatile bool pedido_ping = false;
static volatile int8_t pedido_led = -1;     // -1 = nada, 0 = apagar, 1 = acender
static volatile bool pedido_periodo_ack = false;

// Buffers da mensagem recebida (preenchidos pelos callbacks)
static char topico_rx[96];
static char payload_rx[64];
static uint16_t payload_len = 0;

// ---------------------------------------------------------------------------
// Interpretação dos comandos (contexto do lwIP: nada de printf longo nem publish)
// ---------------------------------------------------------------------------
static void tratar_comando(const char *topico, const char *msg) {
    if (strcmp(topico, TOPICO_CMD_PERIODO) == 0) {
        long v = strtol(msg, nullptr, 10);
        if (v < PERIODO_TELEMETRIA_MIN_MS) v = PERIODO_TELEMETRIA_MIN_MS;
        if (v > PERIODO_TELEMETRIA_MAX_MS) v = PERIODO_TELEMETRIA_MAX_MS;
        periodo_ms = (uint32_t)v;
        pedido_periodo_ack = true;
    } else if (strcmp(topico, TOPICO_CMD_PING) == 0) {
        pedido_ping = true;
    } else if (strcmp(topico, TOPICO_CMD_LED) == 0) {
        pedido_led = (msg[0] == '1' || strncmp(msg, "on", 2) == 0) ? 1 : 0;
    }
}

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

static void cb_conexao(mqtt_client_t *c, void *arg, mqtt_connection_status_t status) {
    if (status == MQTT_CONNECT_ACCEPTED) {
        conectado = true;
        // "online" retido substitui o "offline" deixado pelo testamento (LWT)
        const char *online = "online";
        mqtt_publish(c, TOPICO_STATUS, online, strlen(online), 1, 1, nullptr, nullptr);
        mqtt_set_inpub_callback(c, cb_inicio_publicacao, cb_dados_publicacao, nullptr);
        mqtt_subscribe(c, TOPICO_CMD_FILTRO, 1, nullptr, nullptr);
    } else {
        conectado = false;
    }
}

// ---------------------------------------------------------------------------
// Conexões
// ---------------------------------------------------------------------------
bool mqtt_robo_init() {
    if (cyw43_arch_init()) {
        printf("[Wi-Fi] Falha ao iniciar o chip CYW43\n");
        return false;
    }
    cyw43_arch_enable_sta_mode();
    printf("[Wi-Fi] Conectando a \"%s\" (em segundo plano)...\n", WIFI_SSID);
    cyw43_arch_wifi_connect_async(WIFI_SSID, WIFI_SENHA, CYW43_AUTH_WPA2_AES_PSK);
    ultima_tentativa_wifi_ms = to_ms_since_boot(get_absolute_time());
    return true;
}

static void conectar_broker() {
    static mqtt_connect_client_info_t info;
    memset(&info, 0, sizeof(info));
    info.client_id   = MQTT_CLIENT_ID;
    info.keep_alive  = MQTT_KEEPALIVE_S;
    info.will_topic  = TOPICO_STATUS;     // testamento: publicado pelo broker se a Pico cair
    info.will_msg    = "offline";
    info.will_qos    = 1;
    info.will_retain = 1;

    ip_addr_t ip_broker;
    if (!ipaddr_aton(MQTT_BROKER_IP, &ip_broker)) {
        printf("[MQTT] IP do broker invalido: %s\n", MQTT_BROKER_IP);
        return;
    }

    cyw43_arch_lwip_begin();
    if (cliente == nullptr) cliente = mqtt_client_new();
    err_t err = ERR_MEM;
    if (cliente != nullptr) {
        err = mqtt_client_connect(cliente, &ip_broker, MQTT_BROKER_PORTA, cb_conexao, nullptr, &info);
    }
    cyw43_arch_lwip_end();
    printf("[MQTT] Conectando ao broker %s:%d... (err=%d)\n", MQTT_BROKER_IP, MQTT_BROKER_PORTA, (int)err);
}

static void publicar(const char *topico, const char *texto, u8_t qos, u8_t retain) {
    cyw43_arch_lwip_begin();
    mqtt_publish(cliente, topico, texto, (u16_t)strlen(texto), qos, retain, nullptr, nullptr);
    cyw43_arch_lwip_end();
}

static void publicar_telemetria(uint32_t agora_ms, const uint16_t dist[NUM_TOF]) {
    int32_t rssi = 0;
    cyw43_wifi_get_rssi(&cyw43_state, &rssi);

    // Ordem dos vetores = ordem de sensor_TOF.cpp: [0]=XS4, [1]=XS5, [2]=XS3, [3]=XS2
    uint8_t st[NUM_TOF], at[NUM_TOF];
    for (int i = 0; i < NUM_TOF; i++) {
        st[i] = tof_get_debug(i).status;
        at[i] = tof_esta_ativo(i) ? 1 : 0;
    }

    char json[192];
    int n = snprintf(json, sizeof(json),
        "{\"t\":%lu,\"n\":%lu,\"tof\":[%u,%u,%u,%u],\"st\":[%u,%u,%u,%u],"
        "\"ativo\":[%u,%u,%u,%u],\"rssi\":%ld}",
        (unsigned long)agora_ms, (unsigned long)contador_msgs,
        dist[0], dist[1], dist[2], dist[3],
        st[0], st[1], st[2], st[3],
        at[0], at[1], at[2], at[3],
        (long)rssi);
    if (n > 0 && n < (int)sizeof(json)) {
        publicar(TOPICO_TELEMETRIA, json, 0, 0);
        contador_msgs++;
    }
}

void mqtt_robo_tarefa(uint32_t agora_ms, const uint16_t dist_tof[NUM_TOF]) {
    // 1. Wi-Fi: sem enlace, refaz a associação a cada 10 s (sem bloquear os sensores)
    int link = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
    bool link_ok = (link == CYW43_LINK_UP);
    if (link_ok != wifi_link_ok) {
        wifi_link_ok = link_ok;
        if (link_ok) {
            printf("[Wi-Fi] Conectado. IP: %s\n", ip4addr_ntoa(netif_ip4_addr(netif_list)));
        } else {
            printf("[Wi-Fi] Sem conexao (status %d)\n", link);
        }
    }
    if (!link_ok) {
        conectado = false;
        if (agora_ms - ultima_tentativa_wifi_ms >= 10000) {
            ultima_tentativa_wifi_ms = agora_ms;
            printf("[Wi-Fi] Nova tentativa (status %d: -1 falha, -2 rede nao achada, -3 senha)\n", link);
            cyw43_arch_wifi_connect_async(WIFI_SSID, WIFI_SENHA, CYW43_AUTH_WPA2_AES_PSK);
        }
        return;
    }

    // 2. Broker: reconecta a cada 2 s enquanto estiver desconectado
    if (conectado && cliente != nullptr) {
        cyw43_arch_lwip_begin();
        bool ok = mqtt_client_is_connected(cliente);
        cyw43_arch_lwip_end();
        if (!ok) conectado = false;
    }
    if (!conectado) {
        if (agora_ms - ultima_tentativa_broker_ms >= 2000) {
            ultima_tentativa_broker_ms = agora_ms;
            conectar_broker();
        }
        return;
    }

    // 3. Executa os comandos recebidos
    if (pedido_led >= 0) {
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, pedido_led == 1);
        publicar(TOPICO_EVENTOS, pedido_led ? "led=1" : "led=0", 1, 0);
        pedido_led = -1;
    }
    if (pedido_ping) {
        pedido_ping = false;
        publicar(TOPICO_EVENTOS, "pong", 1, 0);
    }
    if (pedido_periodo_ack) {
        pedido_periodo_ack = false;
        char txt[32];
        snprintf(txt, sizeof(txt), "periodo=%lu", (unsigned long)periodo_ms);
        publicar(TOPICO_EVENTOS, txt, 1, 0);
    }

    // 4. Telemetria periódica
    if (agora_ms - ultimo_envio_ms >= periodo_ms) {
        ultimo_envio_ms = agora_ms;
        publicar_telemetria(agora_ms, dist_tof);
    }
}

void mqtt_robo_evento(const char *texto) {
    if (!conectado) return;
    publicar(TOPICO_EVENTOS, texto, 1, 0);
}

bool mqtt_robo_wifi_ok() { return wifi_link_ok; }
bool mqtt_robo_conectado() { return conectado; }
