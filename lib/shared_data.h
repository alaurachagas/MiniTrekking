// ============================================================================
// shared_data.h -- Versão estendida para a telemetria MQTT
// ----------------------------------------------------------------------------
// Baseado em lib/shared_data.h do repositório MiniTrekking. As variáveis
// originais foram mantidas; as novas (marcadas com [MQTT]) reúnem todos os
// dados publicados e os comandos recebidos do dashboard Node-RED.
// ============================================================================
#ifndef SHARED_DATA_H
#define SHARED_DATA_H

#include "pico/stdlib.h"
#include "pico/mutex.h"
#include "pico/critical_section.h"
#include <vector>
#include <utility>

// --- MECANISMOS DE IPC / SINCRONIZAÇÃO ---
extern mutex_t mutex_rota;
extern mutex_t mutex_sensores;
extern critical_section_t cs_estado;

// --- DADOS COMPARTILHADOS ORIGINAIS ---
extern volatile float pos_x_global;
extern volatile float pos_y_global;
extern volatile float yaw_global;

extern volatile uint16_t dist_l1x_global;   // ToF frontal (0 grau)
extern volatile uint16_t dist_s1_global;    // ToF diagonal esquerda (+30 graus)
extern volatile uint16_t dist_s2_global;    // ToF diagonal direita (-30 graus)
extern volatile float erro_dist_global;
extern volatile float erro_ang_global;

extern std::vector<std::pair<int, int>> rota_atual_global;
extern volatile bool flag_recalcular_rota;
extern volatile size_t idx_rota_global;      // [MQTT] reiniciado a cada nova rota

#include "mapeamento.h"
extern bool rota_wifi_grid[MAP_CELLS][MAP_CELLS];

// --- [MQTT] TELEMETRIA COMPLETA (protegida por mutex_sensores) ---
#define NUM_TOF 5
// Ordem: 0 frente, 1 diag. esquerda, 2 diag. direita, 3 lateral esquerda, 4 lateral direita
extern volatile uint16_t dist_tof_global[NUM_TOF];
extern volatile float acc_x_global, acc_y_global;        // IMU ICM-20948 [m/s^2]
extern volatile int32_t pmw_dx_total_global;              // PMW3901: contagens acumuladas
extern volatile int32_t pmw_dy_total_global;
extern volatile float pmw_x_mm_global, pmw_y_mm_global;   // PMW3901 convertido em mm
extern volatile int32_t contagem_esq, contagem_dir;       // encoders (pulsos acumulados)
extern volatile uint16_t cor_rgbc_global[4];               // TCS34725: R, G, B, C
extern volatile bool placa_amarela_global;
extern volatile int16_t pwm_esq_atual, pwm_dir_atual;     // PWM aplicado aos motores

// --- [MQTT] COMANDOS RECEBIDOS DO DASHBOARD ---
enum ModoRobo : uint8_t { MODO_PARADO = 0, MODO_AUTO = 1, MODO_MANUAL = 2 };
extern volatile uint8_t modo_global;
extern volatile int16_t cmd_pwm_esq, cmd_pwm_dir;
extern volatile uint32_t cmd_manual_ms;                   // instante do último comando manual
extern volatile float alvo_x_global, alvo_y_global;       // ponto de interesse do A*

// Assinaturas
void init_shared_sync();
void core1_main(); // Ponto de entrada do Core 1

#endif // SHARED_DATA_H
