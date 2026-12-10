// ============================================================================
// mqtt_config.h -- Parâmetros de rede e tópicos MQTT do MiniTrekking
// ----------------------------------------------------------------------------
// Ajuste SSID, senha e o IP do notebook Linux que executa o broker Mosquitto
// e o Node-RED. O robô entra na rede como estação (STA) e conecta ao broker.
// ============================================================================
#ifndef MQTT_CONFIG_H
#define MQTT_CONFIG_H

// --- Rede Wi-Fi (roteador ou hotspot do notebook) ---
#define WIFI_SSID          "MiniTrekking-IoT"
#define WIFI_SENHA         "SUA_SENHA"

// --- Broker MQTT (Mosquitto no notebook Linux) ---
#define MQTT_BROKER_IP     "192.168.0.10"
#define MQTT_BROKER_PORTA  1883
#define MQTT_CLIENT_ID     "minitrekking-robo1"
#define MQTT_KEEPALIVE_S   10      // PINGREQ a cada 10 s sem tráfego

// --- Tópicos (hierarquia: projeto/dispositivo/assunto) ---
#define TOPICO_BASE        "minitrekking/robo1"
#define TOPICO_STATUS      TOPICO_BASE "/status"        // online/offline (retido + LWT)
#define TOPICO_TELEMETRIA  TOPICO_BASE "/telemetria"    // JSON com todos os sensores
#define TOPICO_EVENTOS     TOPICO_BASE "/eventos"       // placa amarela, chegada ao alvo
#define TOPICO_CMD_FILTRO  TOPICO_BASE "/cmd/#"         // assinatura com curinga
#define TOPICO_CMD_MODO    TOPICO_BASE "/cmd/modo"      // "parar" | "auto" | "manual"
#define TOPICO_CMD_MOTORES TOPICO_BASE "/cmd/motores"   // {"esq":40,"dir":40}
#define TOPICO_CMD_ALVO    TOPICO_BASE "/cmd/alvo"      // {"x":100,"y":800}

// --- Temporização ---
#define PERIODO_TELEMETRIA_MS  200   // 5 Hz
#define TIMEOUT_MANUAL_MS      1000  // sem comando manual por 1 s -> para os motores

#endif // MQTT_CONFIG_H
