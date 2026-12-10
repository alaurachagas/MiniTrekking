#pragma once

#include <cstdint>
#include <cstddef>
#include <vector>
#include <utility>

// Control state
extern uint8_t estado_corrida;

extern float ultimo_erro_dist;
extern float ultimo_erro_ang;

void control_update();

int calcular_erro_rota_otimizado(float x_atual, float y_atual, float yaw_atual_graus, const std::vector<std::pair<int, int>>& rota, size_t &idx_atual, float &erro_d, float &erro_a, float &erro_lateral);