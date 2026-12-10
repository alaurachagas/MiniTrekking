// ============================================================================
// sensor_IMU.cpp -- ICM-20948 via SPI (versão estendida para a telemetria)
// ----------------------------------------------------------------------------
// Baseado em lib/sensor_IMU.cpp do repositório MiniTrekking. Alterações [MQTT]:
//  - SPI em modo 3, para compartilhar o spi0 com o PMW3901 sem trocar de modo;
//  - offsets do acelerômetro guardados na calibração;
//  - nova função imu_read_accel_xy() com a aceleração dos eixos X e Y.
// ============================================================================
#include "sensor_IMU.h"
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include <math.h>
#include <stdio.h>

#define SPI_PORT spi0
#define PIN_MISO 16 // AD0 - laranja
#define PIN_CS   17 // NCS - amarelo
#define PIN_SCK  18 // SCL - verde
#define PIN_MOSI 19 // SDA - azul

// Fundo de escala padrão do acelerômetro: +-2 g -> 16384 LSB/g
#define ACC_LSB_POR_G 16384.0f
#define G_MS2         9.80665f

static float offset_gy = 0.0f, offset_gz = 0.0f;
static float offset_ax = 0.0f, offset_ay = 0.0f;           // [MQTT]
static float const_sin_r = 0.0f, const_cos_r = 1.0f, const_cos_p = 1.0f;
static float yaw_internal = 0.0f;

static inline void cs_select() {
    asm volatile("nop \n nop \n nop");
    gpio_put(PIN_CS, 0);
    asm volatile("nop \n nop \n nop");
}

static inline void cs_deselect() {
    asm volatile("nop \n nop \n nop");
    gpio_put(PIN_CS, 1);
    asm volatile("nop \n nop \n nop");
}

static void icm_read_registers(uint8_t reg, uint8_t *buf, uint16_t len) {
    reg |= 0x80;
    cs_select();
    spi_write_blocking(SPI_PORT, &reg, 1);
    spi_read_blocking(SPI_PORT, 0, buf, len);
    cs_deselect();
}

static void icm_write_register(uint8_t reg, uint8_t data) {
    reg &= 0x7F;
    uint8_t buf[2] = {reg, data};
    cs_select();
    spi_write_blocking(SPI_PORT, buf, 2);
    cs_deselect();
}

static void calibrar_sensores() {
    int32_t soma_ax = 0, soma_ay = 0, soma_az = 0;
    int32_t soma_gy = 0, soma_gz = 0;
    const int amostras = 500;
    uint8_t buffer[12];

    for (int i = 0; i < amostras; i++) {
        icm_read_registers(0x2D, buffer, 12);   // ACCEL_XOUT_H ... GYRO_ZOUT_L
        soma_ax += (int16_t)((buffer[0] << 8) | buffer[1]);
        soma_ay += (int16_t)((buffer[2] << 8) | buffer[3]);
        soma_az += (int16_t)((buffer[4] << 8) | buffer[5]);
        soma_gy += (int16_t)((buffer[8] << 8) | buffer[9]);
        soma_gz += (int16_t)((buffer[10] << 8) | buffer[11]);
        sleep_ms(2);
    }

    offset_gy = (float)soma_gy / amostras;
    offset_gz = (float)soma_gz / amostras;

    float ax_med = (float)soma_ax / amostras;
    float ay_med = (float)soma_ay / amostras;
    float az_med = (float)soma_az / amostras;

    // [MQTT] Parcela estática (gravidade projetada por inclinação de montagem)
    offset_ax = ax_med;
    offset_ay = ay_med;

    float roll_rad = atan2(ay_med, az_med);
    float pitch_rad = atan2(-ax_med, sqrt(ay_med * ay_med + az_med * az_med));
    const_sin_r = sin(roll_rad);
    const_cos_r = cos(roll_rad);
    const_cos_p = cos(pitch_rad);
}

void imu_init() {
    spi_init(SPI_PORT, 1000 * 1000);
    // [MQTT] Modo 3 (CPOL=1, CPHA=1): aceito pelo ICM-20948 e exigido pelo PMW3901
    spi_set_format(SPI_PORT, 8, SPI_CPOL_1, SPI_CPHA_1, SPI_MSB_FIRST);

    gpio_set_function(PIN_MISO, GPIO_FUNC_SPI);
    gpio_set_function(PIN_SCK, GPIO_FUNC_SPI);
    gpio_set_function(PIN_MOSI, GPIO_FUNC_SPI);
    gpio_init(PIN_CS);
    gpio_set_dir(PIN_CS, GPIO_OUT);
    gpio_put(PIN_CS, 1);
    sleep_ms(50);

    uint8_t who_am_i = 0;
    icm_read_registers(0x00, &who_am_i, 1);
    printf("SPI IMU: WHO_AM_I = 0x%02X\n", who_am_i);
    if (who_am_i != 0xEA) {
        while (true) {
            printf("ICM-20948 nao detectado. Verifique MISO, MOSI, SCK, CS e alimentacao.\n");
            sleep_ms(1000);
        }
    }

    icm_write_register(0x06, 0x01); // PWR_MGMT_1: acorda o sensor
    sleep_ms(50);
    icm_write_register(0x03, 0x10); // USER_CTRL: desativa a interface I2C
    sleep_ms(10);

    icm_write_register(0x7F, 0x20); // Banco 2
    icm_write_register(0x01, 0x19); // GYRO_CONFIG_1: DLPF ativo
    icm_write_register(0x7F, 0x00); // Banco 0

    calibrar_sensores();
}

void imu_update(float dt, float &yaw) {
    uint8_t buffer_gyro[4];
    icm_read_registers(0x35, buffer_gyro, 4);   // GYRO_YOUT_H ... GYRO_ZOUT_L

    float raw_gy = (float)((int16_t)((buffer_gyro[0] << 8) | buffer_gyro[1]));
    float raw_gz = (float)((int16_t)((buffer_gyro[2] << 8) | buffer_gyro[3]));
    float gy = (raw_gy - offset_gy) / 131.0f;
    float gz = (raw_gz - offset_gz) / 131.0f;

    float yaw_rate_world = gz;
    if (fabs(const_cos_p) > 0.01f) {
        yaw_rate_world = gy * (const_sin_r / const_cos_p) + gz * (const_cos_r / const_cos_p);
    }
    yaw_internal = yaw_internal + (yaw_rate_world * dt);
    yaw = yaw_internal;
}

// [MQTT] Lê ACCEL_XOUT e ACCEL_YOUT (0x2D a 0x30) e remove a parcela estática
void imu_read_accel_xy(float &ax, float &ay) {
    uint8_t buf[4];
    icm_read_registers(0x2D, buf, 4);
    float raw_ax = (float)((int16_t)((buf[0] << 8) | buf[1]));
    float raw_ay = (float)((int16_t)((buf[2] << 8) | buf[3]));
    ax = (raw_ax - offset_ax) / ACC_LSB_POR_G * G_MS2;
    ay = (raw_ay - offset_ay) / ACC_LSB_POR_G * G_MS2;
}
