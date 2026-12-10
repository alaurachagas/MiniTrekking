// ============================================================================
// mqtt_config.h -- Rede Wi-Fi, broker e tópicos MQTT do MiniTrekking
// ----------------------------------------------------------------------------
// AJUSTE ANTES DE COMPILAR: nome e senha da rede e o IP do computador que
// executa o broker (Mosquitto). A Pico entra na rede como estação (cliente),
// conecta ao broker e troca mensagens com ele.
// ============================================================================
#ifndef MQTT_CONFIG_H
#define MQTT_CONFIG_H

// --- Rede Wi-Fi (roteador ou hotspot do celular/notebook, 2,4 GHz) ---
#define WIFI_SSID          "MiniTrekking-IoT"
#define WIFI_SENHA         "SUA_SENHA"

// --- Broker MQTT ---
#define MQTT_BROKER_IP     "192.168.0.10"
#define MQTT_BROKER_PORTA  1883
#define MQTT_CLIENT_ID     "minitrekking-robo1"
#define MQTT_KEEPALIVE_S   10      // PINGREQ a cada 10 s sem tráfego

// --- Tópicos (projeto/dispositivo/assunto) ---
#define TOPICO_BASE          "minitrekking/robo1"
#define TOPICO_STATUS        TOPICO_BASE "/status"       // "online"/"offline" (retido + LWT)
#define TOPICO_TELEMETRIA    TOPICO_BASE "/telemetria"   // JSON com os 4 ToF
#define TOPICO_EVENTOS       TOPICO_BASE "/eventos"      // respostas aos comandos
#define TOPICO_CMD_FILTRO    TOPICO_BASE "/cmd/#"        // assinatura com curinga
#define TOPICO_CMD_PERIODO   TOPICO_BASE "/cmd/periodo"  // ms entre telemetrias: "200"
#define TOPICO_CMD_PING      TOPICO_BASE "/cmd/ping"     // qualquer texto -> "pong" em eventos
#define TOPICO_CMD_LED       TOPICO_BASE "/cmd/led"      // "1"/"on" ou "0"/"off" (LED da placa)

// --- Temporização ---
#define PERIODO_TELEMETRIA_MS      200    // 5 Hz (padrão; alterável por cmd/periodo)
#define PERIODO_TELEMETRIA_MIN_MS  100    // os ToF medem a cada 100 ms
#define PERIODO_TELEMETRIA_MAX_MS  10000

#endif // MQTT_CONFIG_H
