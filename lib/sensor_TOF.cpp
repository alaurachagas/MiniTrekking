// ============================================================================
// sensor_TOF.cpp -- Cinco sensores VL53L1X no mesmo barramento I2C (i2c0)
// ----------------------------------------------------------------------------
// Baseado em lib/sensor_TOF.cpp do repositório MiniTrekking, que usava um
// VL53L1X e dois VL53L0X. Aqui os cinco sensores são VL53L1X e cada um recebe
// um endereço único durante a inicialização, ligando-os um a um pelo XSHUT.
// ============================================================================
#include "sensor_TOF.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include <stdio.h>
#include "I2C.h"
#include "VL53L1X.h"

#define TOF_I2C_SDA_PIN 4
#define TOF_I2C_SCL_PIN 5
#define ENDERECO_PADRAO 0x29

// XSHUT de cada sensor e endereço atribuído (frente, diag E, diag D, lat E, lat D)
static const uint8_t PINOS_XSHUT[NUM_TOF_SENSORES] = {11, 12, 13, 14, 15};
static const uint8_t ENDERECOS[NUM_TOF_SENSORES]   = {0x30, 0x31, 0x32, 0x33, 0x34};
// Alcance útil adotado em cada direção (mm)
static const uint16_t ALCANCE_MAX[NUM_TOF_SENSORES] = {4000, 1300, 1300, 1300, 1300};

static I2C i2c_bus(i2c0, TOF_I2C_SDA_PIN, TOF_I2C_SCL_PIN);
static uint16_t dev[NUM_TOF_SENSORES];
static uint8_t polaridade[NUM_TOF_SENSORES];
static bool presente[NUM_TOF_SENSORES];

static inline bool dado_pronto(int i) {
    uint8_t status;
    VL53L1X_RdByte(dev[i], 0x0031, &status);
    return (status & 0x01) == polaridade[i];
}

void tof_init() {
    gpio_pull_up(TOF_I2C_SDA_PIN);
    gpio_pull_up(TOF_I2C_SCL_PIN);
    i2c_bus.begin();
    i2c_bus.setClock(400000);

    // 1. Desliga todos os sensores (todos nasceriam no mesmo endereço 0x29)
    for (int i = 0; i < NUM_TOF_SENSORES; i++) {
        gpio_init(PINOS_XSHUT[i]);
        gpio_set_dir(PINOS_XSHUT[i], GPIO_OUT);
        gpio_put(PINOS_XSHUT[i], 0);
    }
    sleep_ms(20);

    // 2. Liga um por vez e troca o endereço antes de ligar o próximo
    for (int i = 0; i < NUM_TOF_SENSORES; i++) {
        gpio_put(PINOS_XSHUT[i], 1);
        sleep_ms(15);
        presente[i] = false;
        if (VL53L1X_I2C_Init(ENDERECO_PADRAO, i2c0) == 0) {
            VL53L1X_SetI2CAddress(ENDERECO_PADRAO, ENDERECOS[i] << 1);
            dev[i] = ENDERECOS[i];
            VL53L1X_SensorInit(dev[i]);
            if (i == 0) {
                VL53L1X_SetROI(dev[i], 8, 8);      // cone frontal mais estreito
                VL53L1X_SetDistanceMode(dev[i], 2); // longo alcance (4 m)
            } else {
                VL53L1X_SetDistanceMode(dev[i], 1); // curto alcance (1,3 m)
            }
            VL53L1X_SetTimingBudgetInMs(dev[i], 50);
            VL53L1X_SetInterMeasurementInMs(dev[i], 55);
            VL53L1X_GetInterruptPolarity(dev[i], &polaridade[i]);
            VL53L1X_StartRanging(dev[i]);
            presente[i] = true;
        } else {
            printf("ToF %d nao respondeu\n", i);
        }
    }
}

void tof_update(uint16_t dist[NUM_TOF_SENSORES]) {
    for (int i = 0; i < NUM_TOF_SENSORES; i++) {
        if (!presente[i] || !dado_pronto(i)) continue;
        uint16_t leitura;
        uint8_t status;
        VL53L1X_GetDistance(dev[i], &leitura);
        VL53L1X_GetRangeStatus(dev[i], &status);
        VL53L1X_ClearInterrupt(dev[i]);

        // Status 0 = medida válida; 4 e 7 aceitos como no código original
        if (status == 0 || status == 4 || status == 7) {
            if (leitura >= ALCANCE_MAX[i]) dist[i] = ALCANCE_MAX[i];
            else if (leitura <= 20)        dist[i] = 20;
            else                           dist[i] = leitura;
        } else {
            dist[i] = ALCANCE_MAX[i];   // sem alvo: considera o alcance máximo
        }
    }
}
