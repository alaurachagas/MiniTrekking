#include "shared_data.h"

float pos_x_global = 0.0f;
float pos_y_global = -800.0f;
float yaw_global = 180.0f;

uint16_t dist_l1x_global = 2500;
uint16_t dist_s1_global = 600;
uint16_t dist_s2_global = 600;

float erro_dist_global = 0.0f;
float erro_ang_global = 0.0f;

std::vector<std::pair<int, int>> rota_atual_global;

size_t idx_rota_global = 0;

bool rota_wifi_grid[MAP_CELLS][MAP_CELLS] = {};
int8_t mapa_grid[MAP_CELLS][MAP_CELLS] = {};

critical_section_t cs_estado;

SemaphoreHandle_t mutex_rota = nullptr;
SemaphoreHandle_t mutex_sensores = nullptr;
SemaphoreHandle_t mutex_mapa = nullptr;

void init_shared_sync()
{
    critical_section_init(&cs_estado);

    mutex_rota = xSemaphoreCreateMutex();
    mutex_sensores = xSemaphoreCreateMutex();
    mutex_mapa = xSemaphoreCreateMutex();

    configASSERT(mutex_rota != nullptr);
    configASSERT(mutex_sensores != nullptr);
    configASSERT(mutex_mapa != nullptr);
}