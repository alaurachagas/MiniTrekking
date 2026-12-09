#ifndef SHARED_DATA_H
#define SHARED_DATA_H

#include "pico/stdlib.h"
#include "pico/mutex.h"
#include "pico/critical_section.h"
#include <vector>
#include <utility>
#include "semphr.h"

// --- MECANISMOS DE IPC / SINCRONIZAÇÃO ---
extern SemaphoreHandle_t mutex_rota;
extern SemaphoreHandle_t mutex_sensores;
extern SemaphoreHandle_t mutex_mapa;
extern critical_section_t cs_estado;

// --- DADOS COMPARTILHADOS ---
// Odometria e Cinemática (Protegidos por cs_estado devido às ISRs)
extern float pos_x_global;
extern float pos_y_global;
extern float yaw_global;

// Sensores e Status de Controle (Protegidos por mutex_sensores)
extern uint16_t dist_l1x_global;
extern uint16_t dist_s1_global;
extern uint16_t dist_s2_global;
extern float erro_dist_global;
extern float erro_ang_global;

// Planejamento de Rota (Protegidos por mutex_rota)
extern std::vector<std::pair<int, int>> rota_atual_global;

extern size_t idx_rota_global;

// Matrizes Globais
#include "mapeamento.h"
extern bool rota_wifi_grid[MAP_CELLS][MAP_CELLS];

// Assinaturas
void init_shared_sync();

#endif // SHARED_DATA_H