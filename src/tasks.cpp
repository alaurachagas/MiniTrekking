#include "tasks.h"

#include "FreeRTOS.h"
#include "task.h"

#include "pico/stdlib.h"
#include "shared_data.h"
#include "imu.h"
#include "task_handles.h"

xTaskNotifyGive(path_planning_handle);

void imu_task(void *params)
{
    uint64_t last_time_us =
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

        last_imu_read_ms = current_time;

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
         
        mutex_enter_blocking(&mutex_sensores);
        dist_l1x_global = d_l1x;
        dist_s1_global = d_s1;
        dist_s2_global = d_s2;
        mutex_exit(&mutex_sensores);
        
        last_sensor_read = current_time;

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
        last_color_read = current_time;

        vTaskDelayUntil(
            &last_wake,
            pdMS_TO_TICKS(25)
        );
    }
}

void control_update()
{
    // ==========================================
    // FASE 1: MAPEAMENTO INICIAL (VARREDURA)
    // ==========================================
    if (estado_corrida < 3) {
        critical_section_enter_blocking(&cs_estado);
        float yaw_atual_rad = yaw_global * ((float)M_PI / 180.0f);
        float px = pos_x_global;
        float py = pos_y_global;
        critical_section_exit(&cs_estado);

        float angulo_alvo_rad = 0.0f;

        // Define para onde o robô deve olhar dependendo do estado
        if (estado_corrida == 0) {
            // Olha 45 graus para a esquerda (90 + 45 = 135)
            angulo_alvo_rad = 135.0f * ((float)M_PI / 180.0f); 
        } else if (estado_corrida == 1) {
            // Olha 45 graus para a direita (90 - 45 = 45)
            angulo_alvo_rad = 45.0f * ((float)M_PI / 180.0f);
        } else if (estado_corrida == 2) {
            // Aponta para o primeiro ponto da rota traçada pelo A*
            mutex_enter_blocking(&mutex_rota);
            if (!rota_atual_global.empty()) {
                float alvo_x = grid_to_coord(rota_atual_global[0].first);
                float alvo_y = grid_to_coord(rota_atual_global[0].second);
                angulo_alvo_rad = atan2f(alvo_y - py, alvo_x - px);
            } else {
                angulo_alvo_rad = 90.0f * ((float)M_PI / 180.0f);
            }
            mutex_exit(&mutex_rota);
        }

        // Cálculo do erro angular
        float erro_a_varredura = angulo_alvo_rad - yaw_atual_rad;
        while (erro_a_varredura > (float)M_PI) erro_a_varredura -= 2.0f * (float)M_PI;
        while (erro_a_varredura < -(float)M_PI) erro_a_varredura += 2.0f * (float)M_PI;

        // Gira no próprio eixo de forma lenta (PWM_VARREDURA) para dar tempo do ToF ler
        int pwm_esq = (erro_a_varredura > 0) ? -PWM_VARREDURA : PWM_VARREDURA;
        int pwm_dir = (erro_a_varredura > 0) ? PWM_VARREDURA : -PWM_VARREDURA;

        // Se o erro for menor que ~3 graus (0.05 rad), atingiu o alvo da varredura
        if (fabsf(erro_a_varredura) < 0.05f) {
            set_motores(0, 0);
            estado_corrida++; // Avança para o próximo estágio
        } else {
            set_motores(pwm_esq, pwm_dir);
        }

    } 
    // ==========================================
    // FASE 2: NAVEGAÇÃO PID (Após a varredura)
    // ==========================================
    else {
        if (!rota_atual_global.empty() && idx_rota_global < rota_atual_global.size() && !flag_recalcular_rota) {
            critical_section_enter_blocking(&cs_estado);
            float px = pos_x_global;
            float py = pos_y_global;
            float yaw = yaw_global;
            critical_section_exit(&cs_estado);

            mutex_enter_blocking(&mutex_rota);
            if (!rota_atual_global.empty() && idx_rota_global < rota_atual_global.size()) {
                float e_dist = 0.0f, e_ang = 0.0f, e_lateral = 0.0f; 

                size_t idx_local = idx_rota_global;
                calcular_erro_rota_otimizado(px, py, yaw, rota_atual_global, idx_local, e_dist, e_ang, e_lateral);
                idx_rota_global = idx_local; 

                erro_dist_global = e_dist;
                erro_ang_global = e_ang;

                if (e_lateral > 150.0f) {
                    xTaskNotifyGive(path_planning_handle); 
                }

                float alvo_final_x = grid_to_coord(rota_atual_global.back().first);
                float alvo_final_y = grid_to_coord(rota_atual_global.back().second);
                float dist_objetivo_final = sqrtf(powf(alvo_final_x - px, 2) + powf(alvo_final_y - py, 2));

                if (dist_objetivo_final < 60.0f) {
                    set_motores(0, 0);
                    idx_rota_global = rota_atual_global.size(); 
                } else {
                    // 1. Cálculo das Derivadas (Variação do erro no tempo)
                    // Como o loop roda cravado em 10ms (100Hz), o 'dt' é constante.
                    // Deixamos a divisão por dt embutida no valor da própria constante KD.
                    float d_dist = e_dist - ultimo_erro_dist;
                    float d_ang = e_ang - ultimo_erro_ang;
                    
                    // Atualiza a memória para o próximo ciclo
                    ultimo_erro_dist = e_dist;
                    ultimo_erro_ang = e_ang;

                    // 2. Cálculo PD
                    // A parcela linear continua condicionada ao alinhamento angular
                    float v_linear = 0.0f;
                    if (fabsf(e_ang) < 0.78f) {
                        v_linear = (e_dist * KP_LINEAR) + (d_dist * KD_LINEAR);
                    }
                    
                    float w_angular = (e_ang * KP_ANGULAR) + (d_ang * KD_ANGULAR);

                    int pwm_esq = (int)(v_linear - w_angular);
                    int pwm_dir = (int)(v_linear + w_angular);
                    
                    // 3. Compensação de Zona Morta com Histerese (Tolerância Zero)
                    // Se o PWM exigido for muito baixo (< 5), consideramos que chegou no limite 
                    // de precisão mecânica e cortamos a força para evitar "chattering".
                    if (abs(pwm_esq) < 5) pwm_esq = 0;
                    else if (pwm_esq > 0 && pwm_esq < PWM_MIN_MOVER) pwm_esq = PWM_MIN_MOVER;
                    else if (pwm_esq < 0 && pwm_esq > -PWM_MIN_MOVER) pwm_esq = -PWM_MIN_MOVER;

                    if (abs(pwm_dir) < 5) pwm_dir = 0;
                    else if (pwm_dir > 0 && pwm_dir < PWM_MIN_MOVER) pwm_dir = PWM_MIN_MOVER;
                    else if (pwm_dir < 0 && pwm_dir > -PWM_MIN_MOVER) pwm_dir = -PWM_MIN_MOVER;

                    // 4. Limitação Máxima de Segurança (Mantida em 70)
                    if (pwm_esq > PWM_MAX_TESTE) pwm_esq = PWM_MAX_TESTE;
                    if (pwm_esq < -PWM_MAX_TESTE) pwm_esq = -PWM_MAX_TESTE;
                    if (pwm_dir > PWM_MAX_TESTE) pwm_dir = PWM_MAX_TESTE;
                    if (pwm_dir < -PWM_MAX_TESTE) pwm_dir = -PWM_MAX_TESTE;

                    set_motores(pwm_esq, pwm_dir);
                }
            }
            mutex_exit(&mutex_rota);
        } else {
            erro_dist_global = 0.0f;
            erro_ang_global = 0.0f;
            set_motores(0, 0);
        }
    }
    last_control_update = current_time;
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

        mutex_enter_blocking(&mutex_sensores);
        uint16_t tof_frente = dist_l1x_global;
        uint16_t tof_esq = dist_s1_global;
        uint16_t tof_dir = dist_s2_global;
        mutex_exit(&mutex_sensores);

        float yaw_rad = rob_yaw * ((float)M_PI / 180.0f);
        float offsets_l1x[3] = {-0.131f, 0.0f, 0.131f}; 
        float offsets_l0x[3] = {-0.218f, 0.0f, 0.218f}; 

        // Raycasting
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

        wifi_atualizar_dados(rob_x, rob_y, rob_yaw, tof_frente, tof_esq, tof_dir);

        // Verifica se a rota antiga foi obstruída pelas novas leituras
        mutex_enter_blocking(&mutex_rota);
        if (!rota_atual_global.empty() && verificar_rota_bloqueada(rota_atual_global)) {
            xTaskNotifyGive(path_planning_handle); 
        }
        mutex_exit(&mutex_rota);

        last_map_update = current_time;
    }
}


void path_planning_task(void *params)
{
    const float poi_x = 100.0f;
    const float poi_y = 800.0f;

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
        auto nova_rota = calcular_A_star(grid_start_x, grid_start_y, grid_goal_x, grid_goal_y);
        
        // Bloqueia para sobreescrever a rota oficial
        mutex_enter_blocking(&mutex_rota);
        rota_atual_global = nova_rota;
        
        
        memset(rota_wifi_grid, 0, sizeof(rota_wifi_grid));
        for(auto const& ponto : rota_atual_global) {
            rota_wifi_grid[ponto.first][ponto.second] = true; 
        }
        
        flag_recalcular_rota = false;
        mutex_exit(&mutex_rota);
    }
}

void wifi_init_task(void *params)
{
    wifi_init_ap();

    // Initialization is complete.
    vTaskDelete(NULL);
}