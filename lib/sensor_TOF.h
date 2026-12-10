#pragma once
#include <cstdint>

// Versão estendida: cinco sensores VL53L1X no barramento i2c0
// Ordem: 0 frente, 1 diag. esquerda (+30 graus), 2 diag. direita (-30 graus),
//        3 lateral esquerda (+90 graus), 4 lateral direita (-90 graus)
#define NUM_TOF_SENSORES 5

void tof_init();
void tof_update(uint16_t dist[NUM_TOF_SENSORES]);
