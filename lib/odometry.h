#pragma once


extern PIO pio_global;

void odometria_init();
int32_t get_encoder_count(PIO pio, uint sm);
void odometria_update();

