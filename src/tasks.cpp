#include "tasks.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "pico/stdlib.h"

#include "shared_data.h"
#include "task_handles.h"

#include "sensor_IMU.h"
#include "sensor_TOF.h"
#include "sensor_cor.h"

#include "navegacao.h"
#include "mapeamento.h"
#include "wifi.h"

#include "control.h"
#include "odometry.h"

#include <cmath>
#include <cstring>
#include <cstdlib>

// A* initializtion flag
static bool initial_route_requested = false;


void imu_task(void *params)
{
    uint64_t last_imu_time_us =
        to_us_since_boot(get_absolute_time());

    TickType_t last_wake = xTaskGetTickCount();

    while (true)
    {
        uint64_t current_time_imu_us = to_us_since_boot(get_absolute_time());
        float dt_total_sec = (current_time_imu_us - last_imu_time_us) / 1000000.0f;
        last_imu_time_us = current_time_imu_us;

        float yaw_lido = 0.0f;
        imu_update(dt_total_sec, yaw_lido); 

        critical_section_enter_blocking(&cs_estado);
        yaw_global = yaw_lido + 90.0f;

        while (yaw_global > 180.0f) yaw_global -= 360.0f;
        while (yaw_global < -180.0f) yaw_global += 360.0f;
        critical_section_exit(&cs_estado);

        vTaskDelayUntil(
            &last_wake,
            pdMS_TO_TICKS(2)
        );
    }
}

void tof_task(void *params)
{
    uint16_t d_l1x = 2500;
    uint16_t d_s1 = 600;
    uint16_t d_s2 = 600;

    TickType_t last_wake = xTaskGetTickCount();

    while (true)
    {
        tof_update(d_l1x, d_s1, d_s2);
         
        xSemaphoreTake(mutex_sensores, portMAX_DELAY);
        dist_l1x_global = d_l1x;
        dist_s1_global = d_s1;
        dist_s2_global = d_s2;
        xSemaphoreGive(mutex_sensores);

        vTaskDelayUntil(
            &last_wake,
            pdMS_TO_TICKS(10)
        );
    }
}

void color_task(void *params)
{
    uint16_t c = 0, r = 0, g = 0, b = 0;

    TickType_t last_wake = xTaskGetTickCount();

    while (true)
    {
        color_update(c, r, g, b);

        vTaskDelayUntil(
            &last_wake,
            pdMS_TO_TICKS(25)
        );
    }
}

void control_task(void *params)
{   
    TickType_t last_wake = xTaskGetTickCount();

    while (true)
    {
        control_update();

        vTaskDelayUntil(
            &last_wake,
            pdMS_TO_TICKS(10)
        );
    }
}

void mapping_task(void *params)
{
    TickType_t last_wake = xTaskGetTickCount();
    
    float poi_x = 100.0f;
    float poi_y = 800.0f;

    while (true)
    {
        // Snapshot seguro da Cinemática e Sensores
        critical_section_enter_blocking(&cs_estado);
        float rob_x = pos_x_global;
        float rob_y = pos_y_global;
        float rob_yaw = yaw_global;
        critical_section_exit(&cs_estado);

        xSemaphoreTake(mutex_sensores, portMAX_DELAY);
        uint16_t tof_frente = dist_l1x_global;
        uint16_t tof_esq = dist_s1_global;
        uint16_t tof_dir = dist_s2_global;
        xSemaphoreGive(mutex_sensores);

        float yaw_rad = rob_yaw * ((float)M_PI / 180.0f);
        float offsets_l1x[3] = {-0.131f, 0.0f, 0.131f}; 
        float offsets_l0x[3] = {-0.218f, 0.0f, 0.218f}; 

        // Raycasting
        
        xSemaphoreTake(mutex_mapa, portMAX_DELAY);
        if (tof_frente > 0) {
            for(int i = 0; i < 3; i++) {
                processar_leitura_tof(rob_x, rob_y, yaw_rad, tof_frente, offsets_l1x[i], 3000);
            }
        }
        if (tof_esq > 0) {
            for(int i = 0; i < 3; i++) {
                processar_leitura_tof(rob_x, rob_y, yaw_rad, tof_esq, ((float)M_PI / 6.0f) + offsets_l0x[i], 400);
            }
        }
        if (tof_dir > 0) {
            for(int i = 0; i < 3; i++) {
                processar_leitura_tof(rob_x, rob_y, yaw_rad, tof_dir, -(float)M_PI / 6.0f + offsets_l0x[i], 400);
            }
        }
        xSemaphoreGive(mutex_mapa);

        wifi_atualizar_dados(rob_x, rob_y, rob_yaw, tof_frente, tof_esq, tof_dir);

        // Verifica se a rota antiga foi obstruída pelas novas leituras
        std::vector<std::pair<int, int>> rota_snapshot;

        xSemaphoreTake(mutex_rota, portMAX_DELAY);
        rota_snapshot = rota_atual_global;
        xSemaphoreGive(mutex_rota);

        xSemaphoreTake(mutex_mapa, portMAX_DELAY);
        bool rota_bloqueada = verificar_rota_bloqueada(rota_atual_global);
        xSemaphoreGive(mutex_mapa);

        xSemaphoreTake(mutex_rota, portMAX_DELAY);
        if (!rota_atual_global.empty() && rota_bloqueada) {
            xTaskNotifyGive(path_planning_handle); 
        }
        else if (!initial_route_requested) {
            xTaskNotifyGive(path_planning_handle); 
            initial_route_requested = true;
        }
        xSemaphoreGive(mutex_rota);

        vTaskDelayUntil(
            &last_wake,
            pdMS_TO_TICKS(100)
        );
    }
}

void path_planning_task(void *params)
{
    const float poi_x = 100.0f;
    const float poi_y = 800.0f;
    int8_t snapshot_mapa_grid[MAP_CELLS][MAP_CELLS] = {};

    while (true)
    {
        // Wait indefinitely until another task requests A*.
        ulTaskNotifyTake(
            pdTRUE,
            portMAX_DELAY
        );

        // Snapshot para o A* não travar mutexes na busca
        critical_section_enter_blocking(&cs_estado);
        int grid_start_x = coord_to_grid(pos_x_global);
        int grid_start_y = coord_to_grid(pos_y_global);
        critical_section_exit(&cs_estado);

        int grid_goal_x = coord_to_grid(poi_x);
        int grid_goal_y = coord_to_grid(poi_y);
        
        // O A* é pesado, roda fora das zonas críticas
        xSemaphoreTake(mutex_mapa, portMAX_DELAY);
        memcpy(snapshot_mapa_grid, mapa_grid, sizeof(mapa_grid));
        xSemaphoreGive(mutex_mapa);
        auto nova_rota = calcular_A_star(grid_start_x, grid_start_y, grid_goal_x, grid_goal_y, snapshot_mapa_grid);
        
        // Bloqueia para sobreescrever a rota oficial
        xSemaphoreTake(mutex_rota, portMAX_DELAY);
        rota_atual_global = nova_rota;
        idx_rota_global = 0;
        
        memset(rota_wifi_grid, 0, sizeof(rota_wifi_grid));
        for(auto const& ponto : rota_atual_global) {
            rota_wifi_grid[ponto.first][ponto.second] = true; 
        }
        xSemaphoreGive(mutex_rota);
    }
}

void wifi_init_task(void *params)
{
    wifi_init_ap();

    // Initialization is complete.
    vTaskDelete(NULL);
}

void odometry_task(void *params)
{
    TickType_t last_wake = xTaskGetTickCount();

    while (true)
    {
        odometria_update();

        vTaskDelayUntil(
            &last_wake,
            pdMS_TO_TICKS(10)
        );
    }
}