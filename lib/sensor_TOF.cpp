#include "sensor_TOF.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include <stdio.h>
#include "VL53L1X.h"

#define TOF_I2C_PORT     i2c0
#define TOF_I2C_SDA_PIN  4
#define TOF_I2C_SCL_PIN  5
#define XSHUT_UNUSED_XS1 15 // Pino físico 20 (mantido em 0 para não colidir em 0x29)

// 100 kHz para diagnóstico estável com 4 módulos; após todos funcionarem, pode subir para (400 * 1000)
#define TOF_I2C_FREQ_HZ (100 * 1000)

// --- PARÂMETROS DE ALCANCE MÁXIMO E PRECISÃO ---
#define TOF_TIMING_BUDGET_MS    100
#define TOF_INTERMEASUREMENT_MS 100

// Matriz óptica (SPADs): 16x16 = alcance máximo.
// Se algum sensor enxergar o chão no chassi, reduza TOF_ROI_Y para 10 ou 12.
#define TOF_ROI_X 16
#define TOF_ROI_Y 16

// Exige 2 quadros seguidos sem sinal (status == 2) antes de liberar a leitura para 4000 mm
#define SEM_SINAL_DEBOUNCE 2

// Ordem de boot começando pelos sensores já validados (XS4 e XS5):
// [0] XS4 = GP12 (físico 16) | [1] XS5 = GP11 (físico 15)
// [2] XS3 = GP13 (físico 17) | [3] XS2 = GP14 (físico 19)
// CORREÇÃO: o vetor estava {11, 12, ...}, invertendo XS4 e XS5 em relação aos nomes
// (o commit 2tofVL1 confirma XS4 = GP12 e XS5 = GP11).
static const uint XSHUT_PINS[NUM_TOF]       = {12, 11, 13, 14};
static const uint8_t ENDERECOS_TOF[NUM_TOF] = {0x30, 0x31, 0x32, 0x33};
static const char* NOMES_TOF[NUM_TOF]       = {"XS4", "XS5", "XS3", "XS2"};

// Offset manual em mm (deixe 0 para preservar a calibração de fábrica da ST)
static const int16_t TOF_OFFSETS_MM[NUM_TOF] = {0, 0, 0, 0};

static uint16_t dev_tof[NUM_TOF];
static uint8_t polaridade_tof[NUM_TOF];
static bool tof_ativo[NUM_TOF];

// Buffers para filtro de mediana de 3 amostras e debounce de campo aberto
static uint16_t hist_dist[NUM_TOF][3];
static uint8_t hist_idx[NUM_TOF];
static bool filtro_iniciado[NUM_TOF];
static uint8_t cont_sem_sinal[NUM_TOF];
static TofDebugInfo debug_tof[NUM_TOF];

static inline void log_flush() {
    fflush(stdout);
    sleep_ms(10);
}

static inline bool is_data_ready_L1X(int idx) {
    uint8_t status = 0;
    if (VL53L1X_RdByte(dev_tof[idx], 0x0031, &status) != 0) {
        return false;
    }
    return (status & 0x01) == polaridade_tof[idx];
}

static inline bool ack_em(uint8_t addr) {
    uint8_t dummy = 0;
    return i2c_read_timeout_us(TOF_I2C_PORT, addr, &dummy, 1, false, 5000) >= 0;
}

// Recuperação do barramento: se um escravo ficou no meio de uma leitura (SDA preso em 0),
// 9 pulsos de SCL fazem ele terminar o byte e soltar o SDA; depois gera um STOP.
static bool recuperar_barramento() {
    gpio_init(TOF_I2C_SCL_PIN);
    gpio_set_dir(TOF_I2C_SCL_PIN, GPIO_OUT);
    gpio_put(TOF_I2C_SCL_PIN, 1);
    for (int k = 0; k < 9 && !gpio_get(TOF_I2C_SDA_PIN); k++) {
        gpio_put(TOF_I2C_SCL_PIN, 0); sleep_us(10);
        gpio_put(TOF_I2C_SCL_PIN, 1); sleep_us(10);
    }
    // STOP: SDA sobe com SCL em 1
    gpio_init(TOF_I2C_SDA_PIN);
    gpio_set_dir(TOF_I2C_SDA_PIN, GPIO_OUT);
    gpio_put(TOF_I2C_SDA_PIN, 0); sleep_us(10);
    gpio_put(TOF_I2C_SCL_PIN, 1); sleep_us(10);
    gpio_set_dir(TOF_I2C_SDA_PIN, GPIO_IN);     // solta o SDA (pull-up)
    gpio_set_dir(TOF_I2C_SCL_PIN, GPIO_IN);
    gpio_pull_up(TOF_I2C_SDA_PIN);
    gpio_pull_up(TOF_I2C_SCL_PIN);
    sleep_ms(2);
    return gpio_get(TOF_I2C_SDA_PIN) && gpio_get(TOF_I2C_SCL_PIN);
}

// Aguarda o firmware interno do VL53L1X terminar o boot (registrador 0x00E5, bit 0)
static bool aguardar_boot(uint16_t addr, uint32_t timeout_ms) {
    absolute_time_t limite = make_timeout_time_ms(timeout_ms);
    while (!time_reached(limite)) {
        uint8_t estado = 0;
        if (VL53L1X_BootState(addr, &estado) == 0 && (estado & 0x01)) return true;
        sleep_ms(2);
    }
    return false;
}

static inline uint16_t mediana3(uint16_t a, uint16_t b, uint16_t c) {
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }
    return b;
}

void tof_init() {
    // 0. Garante que XS1 (GP15) fique desligado caso haja um 5º sensor plugado
    gpio_init(XSHUT_UNUSED_XS1);
    gpio_set_dir(XSHUT_UNUSED_XS1, GPIO_OUT);
    gpio_put(XSHUT_UNUSED_XS1, 0);

    // 1. Zera estados internos e desliga todos os 4 sensores via XSHUT
    for (int i = 0; i < NUM_TOF; i++) {
        dev_tof[i]         = 0x29;
        polaridade_tof[i]  = 0;
        tof_ativo[i]       = false;
        hist_dist[i][0]    = 0;
        hist_dist[i][1]    = 0;
        hist_dist[i][2]    = 0;
        hist_idx[i]        = 0;
        filtro_iniciado[i] = false;
        cont_sem_sinal[i]  = 0;
        debug_tof[i]       = {255, 0, 0, 0};

        gpio_init(XSHUT_PINS[i]);
        gpio_set_dir(XSHUT_PINS[i], GPIO_OUT);
        gpio_put(XSHUT_PINS[i], 0);
    }
    sleep_ms(20);

    // 2. Testa eletricamente SDA e SCL antes de iniciar o I2C
    gpio_init(TOF_I2C_SDA_PIN);
    gpio_init(TOF_I2C_SCL_PIN);
    gpio_set_dir(TOF_I2C_SDA_PIN, GPIO_IN);
    gpio_set_dir(TOF_I2C_SCL_PIN, GPIO_IN);
    gpio_pull_up(TOF_I2C_SDA_PIN);
    gpio_pull_up(TOF_I2C_SCL_PIN);
    sleep_ms(2);

    bool sda_ok = gpio_get(TOF_I2C_SDA_PIN);
    bool scl_ok = gpio_get(TOF_I2C_SCL_PIN);
    printf("[DIAG] Barramento em repouso -> SDA=%d | SCL=%d\n", sda_ok, scl_ok);
    log_flush();

    if (!sda_ok || !scl_ok) {
        // Um sensor pode ter ficado no meio de uma leitura quando a Pico reiniciou
        // (os sensores continuam alimentados). Tenta liberar o barramento antes de desistir.
        printf("[DIAG] Barramento preso: tentando recuperar com 9 pulsos de SCL...\n");
        log_flush();
        if (recuperar_barramento()) {
            printf("[DIAG] Barramento recuperado -> SDA=1 | SCL=1\n");
            log_flush();
        } else {
            printf("[ERRO] Barramento I2C travado em 0V mesmo com todos os XSHUT=0 e apos a\n"
                   "       recuperacao. Desligue a alimentacao dos sensores (bateria/USB) e\n"
                   "       verifique curto no SDA ou um modulo com XSHUT sem ligacao.\n");
            log_flush();
            return;
        }
    }

    // 3. Inicializa o barramento I2C0
    i2c_init(TOF_I2C_PORT, TOF_I2C_FREQ_HZ);
    gpio_set_function(TOF_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(TOF_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(TOF_I2C_SDA_PIN);
    gpio_pull_up(TOF_I2C_SCL_PIN);

    // Com todos os XSHUT em 0, NENHUM dispositivo deveria responder em endereço algum.
    // O VL53L1X guarda o endereço novo até perder a alimentação: um módulo cujo XSHUT
    // não está realmente ligado ao GPIO continua em 0x30..0x33 de uma execução anterior
    // e colide com o sensor que receber o mesmo endereço agora.
    uint8_t dummy = 0;
    int encontrados = 0;
    printf("[DIAG] Varredura com todos XSHUT=0:");
    for (uint8_t a = 0x08; a <= 0x77; a++) {
        if (ack_em(a)) {
            printf(" 0x%02X", a);
            encontrados++;
        }
    }
    printf(encontrados ? "  <- XSHUT sem controle! (desligue a alimentacao dos sensores)\n"
                       : " nenhum (OK)\n");
    log_flush();

    // 4. Acorda, valida, reendereça e configura um sensor por vez
    for (int i = 0; i < NUM_TOF; i++) {
        printf("-> [%d] %s (XSHUT GP%u): acordando...\n", i, NOMES_TOF[i], XSHUT_PINS[i]);
        log_flush();

        // Se 0x29 já responde ANTES de acordar este sensor, um sensor anterior reiniciou
        // (queda de tensão) e voltou ao endereço de fábrica.
        if (ack_em(0x29)) {
            printf("   [ERRO] 0x29 ocupado antes de acordar %s: um sensor anterior reiniciou!\n"
                   "          Provavel queda de tensao/mau contato na alimentacao dos ToF.\n",
                   NOMES_TOF[i]);
            log_flush();
        }

        gpio_put(XSHUT_PINS[i], 1);
        sleep_ms(5);

        uint16_t addr_padrao = 0x29;
        printf("   Testando ID em 0x29...\n");
        log_flush();

        // O ID pode demorar alguns ms para responder após o XSHUT subir
        VL53L1X_Status_t st_id = -1;
        for (int tent = 0; tent < 10 && st_id != 0; tent++) {
            st_id = VL53L1X_I2C_Init(addr_padrao, TOF_I2C_PORT);
            if (st_id != 0) sleep_ms(5);
        }

        if (st_id == 0) {
            printf("   Trocando endereco para 0x%02X...\n", ENDERECOS_TOF[i]);
            log_flush();

            VL53L1X_SetI2CAddress(addr_padrao, ENDERECOS_TOF[i] << 1);
            dev_tof[i] = ENDERECOS_TOF[i];
            sleep_ms(5);

            int ack_novo  = i2c_read_timeout_us(TOF_I2C_PORT, (uint8_t)dev_tof[i], &dummy, 1, false, 5000);
            int ack_velho = i2c_read_timeout_us(TOF_I2C_PORT, 0x29, &dummy, 1, false, 5000);
            printf("   Pos-troca -> 0x%02X: %s | 0x29: %s\n",
                   dev_tof[i],
                   (ack_novo >= 0) ? "OK" : "SEM ACK",
                   (ack_velho >= 0) ? "AINDA RESPONDE!" : "livre");
            log_flush();

            if (ack_novo < 0) {
                printf("   [ERRO] %s nao respondeu no novo endereco 0x%02X!\n", NOMES_TOF[i], dev_tof[i]);
                log_flush();
                gpio_put(XSHUT_PINS[i], 0);   // desliga: não pode voltar para 0x29 e colidir
                tof_ativo[i] = false;
                continue;
            }

            // Só configura depois que o firmware interno do sensor terminou o boot
            if (!aguardar_boot(dev_tof[i], 100)) {
                printf("   [ERRO] %s nao concluiu o boot em 100 ms\n", NOMES_TOF[i]);
                log_flush();
                gpio_put(XSHUT_PINS[i], 0);
                tof_ativo[i] = false;
                continue;
            }

            printf("   Rodando SensorInit...\n");
            log_flush();

            VL53L1X_Status_t st_init = VL53L1X_SensorInit(dev_tof[i]);
            if (st_init != 0) {
                int voltou = i2c_read_timeout_us(TOF_I2C_PORT, 0x29, &dummy, 1, false, 5000);
                printf("   [ERRO] SensorInit falhou (st=%d: %s) | Voltou p/ 0x29? %s\n",
                       st_init,
                       (st_init == 2) ? "TIMEOUT aguardando 1a medicao" : "erro I2C",
                       (voltou >= 0) ? "SIM (reset/queda de tensao!)" : "NAO");
                log_flush();
                gpio_put(XSHUT_PINS[i], 0);   // desliga o sensor com falha para não atrapalhar os próximos
                tof_ativo[i] = false;
                continue;
            }

            VL53L1X_SetROI(dev_tof[i], TOF_ROI_X, TOF_ROI_Y);
            VL53L1X_SetDistanceMode(dev_tof[i], 2); // Long Range (até 4000 mm)
            VL53L1X_SetTimingBudgetInMs(dev_tof[i], TOF_TIMING_BUDGET_MS);
            VL53L1X_SetInterMeasurementInMs(dev_tof[i], TOF_INTERMEASUREMENT_MS);

            if (TOF_OFFSETS_MM[i] != 0) {
                VL53L1X_SetOffset(dev_tof[i], TOF_OFFSETS_MM[i]);
            }

            VL53L1X_GetInterruptPolarity(dev_tof[i], &polaridade_tof[i]);
            // StartRanging só depois de todos configurados (ver o fim de tof_init):
            // vários lasers medindo ao mesmo tempo durante o boot dos outros podem
            // derrubar a tensão e reiniciar sensores.

            tof_ativo[i] = true;
            printf("   ToF [%d] %s OK -> 0x%02X | Long Range %dx%d %dms\n",
                   i, NOMES_TOF[i], dev_tof[i], TOF_ROI_X, TOF_ROI_Y, TOF_TIMING_BUDGET_MS);
        } else {
            gpio_put(XSHUT_PINS[i], 0);       // ausente ou sem resposta: mantém desligado
            tof_ativo[i] = false;
            int ack = i2c_read_timeout_us(TOF_I2C_PORT, 0x29, &dummy, 1, false, 5000);
            uint16_t id = 0;
            if (ack >= 0) {
                VL53L1X_GetSensorId(0x29, &id);
            }
            printf("   [ERRO] ToF [%d] %s falhou em 0x29! ACK: %s | ID: 0x%04X (esp: 0xEACC)\n",
                   i, NOMES_TOF[i], (ack >= 0) ? "SIM" : "NAO", id);
        }
        log_flush();
    }

    // 5. Inicia as medições de todos os sensores que passaram pela configuração
    for (int i = 0; i < NUM_TOF; i++) {
        if (!tof_ativo[i]) continue;
        if (VL53L1X_StartRanging(dev_tof[i]) != 0) {
            printf("   [ERRO] %s (0x%02X) nao aceitou StartRanging\n", NOMES_TOF[i], dev_tof[i]);
            tof_ativo[i] = false;
        }
    }
    log_flush();
}

void tof_update(uint16_t dist_tof[NUM_TOF]) {
    for (int i = 0; i < NUM_TOF; i++) {
        if (!tof_ativo[i]) continue;

        if (is_data_ready_L1X(i)) {
            VL53L1X_Result_t res;

            // Lê distância, status, sinal e luz ambiente em uma única transação I2C
            if (VL53L1X_GetResult(dev_tof[i], &res) != 0) {
                continue;
            }
            VL53L1X_ClearInterrupt(dev_tof[i]);

            debug_tof[i].status     = res.status;
            debug_tof[i].dist_bruta = res.distance;
            debug_tof[i].sig_spad   = res.sigPerSPAD;
            debug_tof[i].ambient    = res.ambient;

            if (res.status == 0) {
                // Medição estritamente válida
                cont_sem_sinal[i] = 0;

                uint16_t d = res.distance;
                if (d > TOF_MAX_DIST_MM) d = TOF_MAX_DIST_MM;
                else if (d < TOF_MIN_DIST_MM) d = TOF_MIN_DIST_MM;

                if (!filtro_iniciado[i]) {
                    hist_dist[i][0] = hist_dist[i][1] = hist_dist[i][2] = d;
                    filtro_iniciado[i] = true;
                    dist_tof[i] = d;
                } else {
                    hist_dist[i][hist_idx[i]] = d;
                    hist_idx[i] = (hist_idx[i] + 1) % 3;
                    dist_tof[i] = mediana3(hist_dist[i][0], hist_dist[i][1], hist_dist[i][2]);
                }
            } else if (res.status == 2) {
                // Signal Fail: campo aberto além do alcance
                if (cont_sem_sinal[i] < SEM_SINAL_DEBOUNCE) {
                    cont_sem_sinal[i]++;
                }
                if (cont_sem_sinal[i] >= SEM_SINAL_DEBOUNCE) {
                    dist_tof[i] = TOF_MAX_DIST_MM;
                    hist_dist[i][0] = hist_dist[i][1] = hist_dist[i][2] = TOF_MAX_DIST_MM;
                    filtro_iniciado[i] = true;
                }
            }
            // Status 1, 4 e 7 descartados para evitar obstáculos fantasmas ou apagar paredes
        }
    }
}

TofDebugInfo tof_get_debug(int idx) {
    if (idx < 0 || idx >= NUM_TOF) {
        return {255, 0, 0, 0};
    }
    return debug_tof[idx];
}

const char* tof_get_nome(int idx) {
    if (idx < 0 || idx >= NUM_TOF) return "???";
    return NOMES_TOF[idx];
}

uint8_t tof_get_endereco(int idx) {
    if (idx < 0 || idx >= NUM_TOF) return 0x00;
    return ENDERECOS_TOF[idx];
}

bool tof_esta_ativo(int idx) {
    if (idx < 0 || idx >= NUM_TOF) return false;
    return tof_ativo[idx];
}