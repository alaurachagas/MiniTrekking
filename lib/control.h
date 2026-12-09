#pragma once

// Control state
extern uint8_t estado_corrida;

extern float ultimo_erro_dist;
extern float ultimo_erro_ang;

// Control constants
extern constexpr float KP_LINEAR = 0.8f;
extern constexpr float KD_LINEAR = 1.5f;

extern constexpr float KP_ANGULAR = 45.0f;
extern constexpr float KD_ANGULAR = 15.0f;

extern constexpr int PWM_MAX_TESTE = 70;
extern constexpr int PWM_MIN_MOVER = 30;
extern constexpr int PWM_VARREDURA = 35;

void control_update();

int calcular_erro_rota_otimizado(float x_atual, float y_atual, float yaw_atual_graus, const std::vector<std::pair<int, int>>& rota, size_t &idx_atual, float &erro_d, float &erro_a, float &erro_lateral);