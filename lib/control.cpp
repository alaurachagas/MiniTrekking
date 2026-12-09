#include "control.h"
#include "control.h"
#include "shared_data.h"
#include "motors.h"
#include "mapeamento.h"
#include "task_handles.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include <cmath>
#include <cstdlib>

// Control state
uint8_t estado_corrida = 0;

float ultimo_erro_dist = 0.0f;
float ultimo_erro_ang = 0.0f;

// Control constants
extern constexpr float KP_LINEAR = 0.8f;
extern constexpr float KD_LINEAR = 1.5f;

extern constexpr float KP_ANGULAR = 45.0f;
extern constexpr float KD_ANGULAR = 15.0f;

extern constexpr int PWM_MAX_TESTE = 70;
extern constexpr int PWM_MIN_MOVER = 30;
extern constexpr int PWM_VARREDURA = 35;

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
            xSemaphoreTake(mutex_rota, portMAX_DELAY);
            if (!rota_atual_global.empty()) {
                float alvo_x = grid_to_coord(rota_atual_global[0].first);
                float alvo_y = grid_to_coord(rota_atual_global[0].second);
                angulo_alvo_rad = atan2f(alvo_y - py, alvo_x - px);
            } else {
                angulo_alvo_rad = 90.0f * ((float)M_PI / 180.0f);
            }
            xSemaphoreGive(mutex_rota);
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
        xSemaphoreTake(mutex_rota, portMAX_DELAY);
        if (!rota_atual_global.empty() && idx_rota_global < rota_atual_global.size()) {
            critical_section_enter_blocking(&cs_estado);
            float px = pos_x_global;
            float py = pos_y_global;
            float yaw = yaw_global;
            critical_section_exit(&cs_estado);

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
            
        } else {
            erro_dist_global = 0.0f;
            erro_ang_global = 0.0f;
            set_motores(0, 0);
        }
        xSemaphoreGive(mutex_rota);
    }
}

int calcular_erro_rota_otimizado(float x_atual, float y_atual, float yaw_atual_graus, const std::vector<std::pair<int, int>>& rota, size_t &idx_atual, float &erro_d, float &erro_a, float &erro_lateral) 
{
    if (rota.empty() || idx_atual >= rota.size()) {
        erro_d = 0.0f; erro_a = 0.0f; erro_lateral = 0.0f;
        return 0;
    }

    float min_dist_sq = 99999999.0f;
    size_t melhor_idx = idx_atual;

    size_t limite_busca = std::min(rota.size(), idx_atual + 5);

    for (size_t i = idx_atual; i < limite_busca; i++) {
        float px = grid_to_coord(rota[i].first);
        float py = grid_to_coord(rota[i].second);
        
        float dx = px - x_atual;
        float dy = py - y_atual;
        float dist_sq = (dx * dx) + (dy * dy); 

        if (dist_sq < min_dist_sq) {
            min_dist_sq = dist_sq;
            melhor_idx = i;
        }
    }

    idx_atual = melhor_idx;
    erro_lateral = sqrtf(min_dist_sq);

    size_t lookahead = std::min(rota.size() - 1, idx_atual + 3);
    
    float alvo_x = grid_to_coord(rota[lookahead].first);
    float alvo_y = grid_to_coord(rota[lookahead].second);

    float dx = alvo_x - x_atual;
    float dy = alvo_y - y_atual;
    
    erro_d = sqrtf((dx * dx) + (dy * dy));
    
    float yaw_rad = yaw_atual_graus * ((float)M_PI / 180.0f);
    float angulo_alvo = atan2f(dy, dx);
    erro_a = angulo_alvo - yaw_rad;
    
    while (erro_a > (float)M_PI) erro_a -= 2.0f * (float)M_PI;
    while (erro_a < -(float)M_PI) erro_a += 2.0f * (float)M_PI;

    return 1; 
}