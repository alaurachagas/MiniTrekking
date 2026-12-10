// ============================================================================
// sensor_PMW3901.h -- Sensor de fluxo óptico PMW3901 (módulo CJMCU-3901)
// ============================================================================
#pragma once
#include <cstdint>

// Inicializa o sensor no barramento spi0 (compartilhado com a IMU), CS em GP22.
bool pmw_init();

// Lê o deslocamento acumulado desde a última leitura (contagens sem unidade).
void pmw_read_motion(int16_t &delta_x, int16_t &delta_y);

// Converte contagens em milímetros para uma altura h (mm) da superfície.
float pmw_contagens_para_mm(int32_t contagens, float altura_mm);
