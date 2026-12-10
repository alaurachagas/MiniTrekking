// ============================================================================
// sensor_PMW3901.cpp -- Driver do PMW3901 para o Pico SDK
// ----------------------------------------------------------------------------
// Adaptação para o Pico SDK do driver Arduino "Bitcraze_PMW3901"
// (Copyright (c) 2017 Bitcraze AB, licença MIT). Registradores, sequência de
// inicialização e tempos de espera seguem o driver original.
//
// Ligações (CJMCU-3901 -> Pico 2 W):
//   3V3 -> 3V3(OUT) | GND -> GND | MIS -> GP16 (MISO) | CLK -> GP18 (SCK)
//   MOS -> GP19 (MOSI) | CS -> GP22 | RST -> 3V3 | MOT e VRE desconectados
// O barramento spi0 é compartilhado com a IMU ICM-20948 (CS em GP17).
// O PMW3901 usa SPI modo 3; o ICM-20948 também aceita o modo 3, então ambos
// operam em modo 3 a 1 MHz (abaixo do limite de 2 MHz do PMW3901).
// ============================================================================
#include "sensor_PMW3901.h"
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include <math.h>
#include <stdio.h>

#define PMW_SPI     spi0
#define PMW_CS_PIN  22
#define PMW_CHIP_ID         0x49
#define PMW_CHIP_ID_INVERSO 0xB6

static inline void cs_baixo() { gpio_put(PMW_CS_PIN, 0); }
static inline void cs_alto()  { gpio_put(PMW_CS_PIN, 1); }

static void reg_write(uint8_t reg, uint8_t valor) {
    uint8_t buf[2] = { (uint8_t)(reg | 0x80u), valor };
    cs_baixo();
    busy_wait_us(50);
    spi_write_blocking(PMW_SPI, buf, 2);
    busy_wait_us(50);
    cs_alto();
    busy_wait_us(200);
}

static uint8_t reg_read(uint8_t reg) {
    uint8_t endereco = reg & 0x7Fu, valor = 0;
    cs_baixo();
    busy_wait_us(50);
    spi_write_blocking(PMW_SPI, &endereco, 1);
    busy_wait_us(50);
    spi_read_blocking(PMW_SPI, 0, &valor, 1);
    busy_wait_us(100);
    cs_alto();
    return valor;
}

// Registradores de otimização de desempenho (sequência do fabricante)
static void init_registradores() {
    static const uint8_t seq1[][2] = {
        {0x7F,0x00},{0x61,0xAD},{0x7F,0x03},{0x40,0x00},{0x7F,0x05},{0x41,0xB3},
        {0x43,0xF1},{0x45,0x14},{0x5B,0x32},{0x5F,0x34},{0x7B,0x08},{0x7F,0x06},
        {0x44,0x1B},{0x40,0xBF},{0x4E,0x3F},{0x7F,0x08},{0x65,0x20},{0x6A,0x18},
        {0x7F,0x09},{0x4F,0xAF},{0x5F,0x40},{0x48,0x80},{0x49,0x80},{0x57,0x77},
        {0x60,0x78},{0x61,0x78},{0x62,0x08},{0x63,0x50},{0x7F,0x0A},{0x45,0x60},
        {0x7F,0x00},{0x4D,0x11},{0x55,0x80},{0x74,0x1F},{0x75,0x1F},{0x4A,0x78},
        {0x4B,0x78},{0x44,0x08},{0x45,0x50},{0x64,0xFF},{0x65,0x1F},{0x7F,0x14},
        {0x65,0x60},{0x66,0x08},{0x63,0x78},{0x7F,0x15},{0x48,0x58},{0x7F,0x07},
        {0x41,0x0D},{0x43,0x14},{0x4B,0x0E},{0x45,0x0F},{0x44,0x42},{0x4C,0x80},
        {0x7F,0x10},{0x5B,0x02},{0x7F,0x07},{0x40,0x41},{0x70,0x00}};
    static const uint8_t seq2[][2] = {
        {0x32,0x44},{0x7F,0x07},{0x40,0x40},{0x7F,0x06},{0x62,0xF0},{0x63,0x00},
        {0x7F,0x0D},{0x48,0xC0},{0x6F,0xD5},{0x7F,0x00},{0x5B,0xA0},{0x4E,0xA8},
        {0x5A,0x50},{0x40,0x80}};

    for (auto &r : seq1) reg_write(r[0], r[1]);
    sleep_ms(100);
    for (auto &r : seq2) reg_write(r[0], r[1]);
}

bool pmw_init() {
    // spi0 já foi iniciado por imu_init(); aqui só se ajusta o formato (modo 3)
    spi_set_baudrate(PMW_SPI, 1000 * 1000);
    spi_set_format(PMW_SPI, 8, SPI_CPOL_1, SPI_CPHA_1, SPI_MSB_FIRST);

    gpio_init(PMW_CS_PIN);
    gpio_set_dir(PMW_CS_PIN, GPIO_OUT);
    cs_alto(); sleep_ms(1);
    cs_baixo(); sleep_ms(1);   // reinicia a interface serial do sensor
    cs_alto(); sleep_ms(1);

    reg_write(0x3A, 0x5A);     // reset de inicialização (power-on reset)
    sleep_ms(5);

    uint8_t id = reg_read(0x00);
    uint8_t id_inv = reg_read(0x5F);
    if (id != PMW_CHIP_ID || id_inv != PMW_CHIP_ID_INVERSO) {
        printf("PMW3901 nao encontrado (ID=0x%02X)\n", id);
        return false;
    }

    // Lê uma vez os registradores de movimento para limpá-los
    for (uint8_t r = 0x02; r <= 0x06; r++) reg_read(r);
    sleep_ms(1);

    init_registradores();
    return true;
}

void pmw_read_motion(int16_t &delta_x, int16_t &delta_y) {
    reg_read(0x02);  // trava os valores de movimento
    delta_x = (int16_t)(((uint16_t)reg_read(0x04) << 8) | reg_read(0x03));
    delta_y = (int16_t)(((uint16_t)reg_read(0x06) << 8) | reg_read(0x05));
}

// Aproximação geométrica: d = contagens * h * FOV / N
//   FOV = 42 graus (campo de visão), N = 35 pixels por eixo (quadro 35 x 35)
float pmw_contagens_para_mm(int32_t contagens, float altura_mm) {
    const float FOV_RAD = 42.0f * (float)M_PI / 180.0f;
    const float N_PIXELS = 35.0f;
    return (float)contagens * altura_mm * FOV_RAD / N_PIXELS;
}
