#pragma once
#include <cstdint>
#include "sensor_TOF.h"

// Inicializa o chip Wi-Fi (CYW43) em modo estação e inicia a conexão à rede
// sem bloquear. Retorna false só se o chip não puder ser inicializado.
bool mqtt_robo_init();

// Chamar a cada volta do laço principal: mantém Wi-Fi e broker conectados
// (reconexão automática) e publica a telemetria no período configurado.
void mqtt_robo_tarefa(uint32_t agora_ms, const uint16_t dist_tof[NUM_TOF]);

// Publica um texto no tópico de eventos (QoS 1)
void mqtt_robo_evento(const char *texto);

bool mqtt_robo_wifi_ok();
bool mqtt_robo_conectado();
