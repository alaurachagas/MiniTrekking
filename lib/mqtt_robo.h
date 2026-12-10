// ============================================================================
// mqtt_robo.h -- Cliente MQTT do MiniTrekking (lwIP + CYW43, Pico 2 W)
// ============================================================================
#ifndef MQTT_ROBO_H
#define MQTT_ROBO_H

#include <stdint.h>

// Conecta à rede Wi-Fi em modo estação (bloqueante, chamado uma vez no Core 1)
bool mqtt_robo_wifi_conectar();

// Máquina de estados: (re)conecta ao broker e publica a telemetria periodicamente.
// Deve ser chamada continuamente no laço do Core 1.
void mqtt_robo_tarefa(uint32_t agora_ms);

// Publica um evento textual (ex.: "placa_amarela", "alvo_atingido")
void mqtt_robo_evento(const char *evento);

bool mqtt_robo_conectado();

#endif // MQTT_ROBO_H
