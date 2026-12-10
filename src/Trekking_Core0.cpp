// ============================================================================
// Trekking_Core0.cpp -- Núcleo 0: sensores, odometria e controle dos motores
// ----------------------------------------------------------------------------
// Baseado em src/Trekking_Core0.cpp do repositório MiniTrekking. A lógica de
// varredura, navegação PD e odometria foi mantida. Alterações [MQTT]:
//  - leitura de 5 ToF, aceleração XY da IMU e deslocamento XY do PMW3901;
//  - variáveis de telemetria compartilhadas com o Core 1 (publicação MQTT);
//  - modos de operação PARADO / AUTO / MANUAL comandados pelo dashboard;
//  - watchdog do modo manual: sem comando por 1 s, os motores param.
// ============================================================================
#include <stdio.h>
#include <math.h>
#include <cstring>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/timer.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "encoder.pio.h"
#include "sensor_TOF.h"
#include "sensor_cor.h"
#include "sensor_IMU.h"
#include "sensor_PMW3901.h"
#include "navegacao.h"
#include "shared_data.h"
#include "mqtt_config.h"

// --- INSTANCIAÇÃO DAS VARIÁVEIS DO IPC (originais) ---
mutex_t mutex_rota;
mutex_t mutex_sensores;
critical_section_t cs_estado;

volatile float pos_x_global = 0.0f;
volatile float pos_y_global = -800.0f;
volatile float yaw_global = 180.0f;

volatile uint16_t dist_l1x_global = 2500;
volatile uint16_t dist_s1_global = 600;
volatile uint16_t dist_s2_global = 600;
volatile float erro_dist_global = 0.0f;
volatile float erro_ang_global = 0.0f;

std::vector<std::pair<int, int>> rota_atual_global;
volatile bool flag_recalcular_rota = true;
volatile size_t idx_rota_global = 0;

bool rota_wifi_grid[MAP_CELLS][MAP_CELLS] = {false};
int8_t mapa_grid[MAP_CELLS][MAP_CELLS] = {0};

// --- [MQTT] TELEMETRIA E COMANDOS ---
volatile uint16_t dist_tof_global[NUM_TOF] = {4000, 1300, 1300, 1300, 1300};
volatile float acc_x_global = 0.0f, acc_y_global = 0.0f;
volatile int32_t pmw_dx_total_global = 0, pmw_dy_total_global = 0;
volatile float pmw_x_mm_global = 0.0f, pmw_y_mm_global = 0.0f;
volatile uint16_t cor_rgbc_global[4] = {0, 0, 0, 0};
volatile bool placa_amarela_global = false;
volatile int16_t pwm_esq_atual = 0, pwm_dir_atual = 0;

volatile uint8_t modo_global = MODO_PARADO;   // o robô inicia parado, por segurança
volatile int16_t cmd_pwm_esq = 0, cmd_pwm_dir = 0;
volatile uint32_t cmd_manual_ms = 0;
volatile float alvo_x_global = 100.0f;
volatile float alvo_y_global = 800.0f;

const float PMW_ALTURA_MM = 80.0f;   // altura do PMW3901 em relação ao piso

void init_shared_sync() {
    mutex_init(&mutex_rota);
    mutex_init(&mutex_sensores);
    critical_section_init(&cs_estado);
}

const uint ENCODER_DIR_PIN_BASE = 20;   // GP20 (A) e GP21 (B)
const uint ENCODER_ESQ_PIN_BASE = 26;   // GP26 (A) e GP27 (B)

// --- PINOS DA PONTE H (TB6612FNG) ---
const uint PWM_A_PIN = 1;   // Motor esquerdo (A)
const uint DIR_A_PIN1 = 3;
const uint DIR_A_PIN2 = 2;
const uint PWM_B_PIN = 10;  // Motor direito (B)
const uint DIR_B_PIN1 = 8;
const uint DIR_B_PIN2 = 9;

static PIO pio_global;
static uint sm_dir, sm_esq;

const float RAIO_RODA_MM = 15.0f;
const float REDUCAO_MOTOR = 10.0f;
const float PULSOS_POR_VOLTA_MOTOR = 14.0f;
const float PPR_TOTAL = REDUCAO_MOTOR * PULSOS_POR_VOLTA_MOTOR;
const float MM_POR_PULSO = (2.0f * (float)M_PI * RAIO_RODA_MM) / PPR_TOTAL;

const float KP_LINEAR = 0.8f;
const float KD_LINEAR = 1.5f;
const float KP_ANGULAR = 45.0f;
const float KD_ANGULAR = 15.0f;

const int PWM_MAX_TESTE = 70;
const int PWM_MIN_MOVER = 30;

float ultimo_erro_dist = 0.0f;
float ultimo_erro_ang = 0.0f;

volatile int32_t contagem_dir = 0;
volatile int32_t contagem_esq = 0;

uint32_t last_control_update = 0;
uint8_t estado_corrida = 0;
const int PWM_VARREDURA = 35;

// --- FUNÇÕES DOS MOTORES ---
void motores_init() {
    gpio_init(DIR_A_PIN1); gpio_set_dir(DIR_A_PIN1, GPIO_OUT);
    gpio_init(DIR_A_PIN2); gpio_set_dir(DIR_A_PIN2, GPIO_OUT);
    gpio_init(DIR_B_PIN1); gpio_set_dir(DIR_B_PIN1, GPIO_OUT);
    gpio_init(DIR_B_PIN2); gpio_set_dir(DIR_B_PIN2, GPIO_OUT);

    gpio_set_function(PWM_A_PIN, GPIO_FUNC_PWM);
    gpio_set_function(PWM_B_PIN, GPIO_FUNC_PWM);
    uint slice_a = pwm_gpio_to_slice_num(PWM_A_PIN);
    uint slice_b = pwm_gpio_to_slice_num(PWM_B_PIN);

    pwm_config config = pwm_get_default_config();
    pwm_config_set_wrap(&config, 255);
    pwm_config_set_clkdiv(&config, 100.0f);
    pwm_init(slice_a, &config, true);
    pwm_init(slice_b, &config, true);
    pwm_set_gpio_level(PWM_A_PIN, 0);
    pwm_set_gpio_level(PWM_B_PIN, 0);
}

void set_motores(int pwm_esq, int pwm_dir) {
    gpio_put(DIR_A_PIN1, pwm_esq >= 0);
    gpio_put(DIR_A_PIN2, pwm_esq < 0);
    pwm_set_gpio_level(PWM_A_PIN, abs(pwm_esq));

    gpio_put(DIR_B_PIN1, pwm_dir >= 0);
    gpio_put(DIR_B_PIN2, pwm_dir < 0);
    pwm_set_gpio_level(PWM_B_PIN, abs(pwm_dir));

    pwm_esq_atual = (int16_t)pwm_esq;   // [MQTT] registra o PWM aplicado
    pwm_dir_atual = (int16_t)pwm_dir;
}

int32_t get_encoder_count(PIO pio, uint sm) {
    pio_sm_exec(pio, sm, pio_encode_in(pio_x, 32));
    pio_sm_exec(pio, sm, pio_encode_push(false, false));
    return (int32_t)pio_sm_get(pio, sm);
}

// TIMER DE ODOMETRIA (100 Hz)
bool odometria_timer_callback(struct repeating_timer *t) {
    critical_section_enter_blocking(&cs_estado);
    float yaw_radianos = yaw_global * ((float)M_PI / 180.0f);

    int32_t leitura_atual_dir = get_encoder_count(pio_global, sm_dir);
    int32_t leitura_atual_esq = -get_encoder_count(pio_global, sm_esq);
    int32_t delta_dir = leitura_atual_dir - contagem_dir;
    int32_t delta_esq = leitura_atual_esq - contagem_esq;
    contagem_dir = leitura_atual_dir;
    contagem_esq = leitura_atual_esq;

    float dist_mm_dir = (float)delta_dir * MM_POR_PULSO;
    float dist_mm_esq = (float)delta_esq * MM_POR_PULSO;
    float delta_centro_mm = (dist_mm_dir + dist_mm_esq) / 2.0f;
    pos_x_global += delta_centro_mm * cosf(yaw_radianos);
    pos_y_global += delta_centro_mm * sinf(yaw_radianos);
    critical_section_exit(&cs_estado);
    return true;
}

int calcular_erro_rota_otimizado(float x_atual, float y_atual, float yaw_atual_graus,
                                 const std::vector<std::pair<int, int>>& rota, size_t &idx_atual,
                                 float &erro_d, float &erro_a, float &erro_lateral) {
    if (rota.empty() || idx_atual >= rota.size()) {
        erro_d = 0.0f; erro_a = 0.0f; erro_lateral = 0.0f;
        return 0;
    }
    float min_dist_sq = 99999999.0f;
    size_t melhor_idx = idx_atual;
    size_t limite_busca = std::min(rota.size(), idx_atual + 5);
    for (size_t i = idx_atual; i < limite_busca; i++) {
        float dx = grid_to_coord(rota[i].first) - x_atual;
        float dy = grid_to_coord(rota[i].second) - y_atual;
        float dist_sq = dx * dx + dy * dy;
        if (dist_sq < min_dist_sq) { min_dist_sq = dist_sq; melhor_idx = i; }
    }
    idx_atual = melhor_idx;
    erro_lateral = sqrtf(min_dist_sq);

    size_t lookahead = std::min(rota.size() - 1, idx_atual + 3);
    float dx = grid_to_coord(rota[lookahead].first) - x_atual;
    float dy = grid_to_coord(rota[lookahead].second) - y_atual;
    erro_d = sqrtf(dx * dx + dy * dy);

    float yaw_rad = yaw_atual_graus * ((float)M_PI / 180.0f);
    erro_a = atan2f(dy, dx) - yaw_rad;
    while (erro_a > (float)M_PI) erro_a -= 2.0f * (float)M_PI;
    while (erro_a < -(float)M_PI) erro_a += 2.0f * (float)M_PI;
    return 1;
}

static int saturar(int v, int lim) { return (v > lim) ? lim : (v < -lim) ? -lim : v; }

// Navegação autônoma original (varredura + PD sobre a rota do A*)
static void controle_autonomo() {
    if (estado_corrida < 3) {
        critical_section_enter_blocking(&cs_estado);
        float yaw_atual_rad = yaw_global * ((float)M_PI / 180.0f);
        float px = pos_x_global, py = pos_y_global;
        critical_section_exit(&cs_estado);

        float angulo_alvo_rad = 0.0f;
        if (estado_corrida == 0) {
            angulo_alvo_rad = 135.0f * ((float)M_PI / 180.0f);
        } else if (estado_corrida == 1) {
            angulo_alvo_rad = 45.0f * ((float)M_PI / 180.0f);
        } else {
            mutex_enter_blocking(&mutex_rota);
            if (!rota_atual_global.empty()) {
                float ax = grid_to_coord(rota_atual_global[0].first);
                float ay = grid_to_coord(rota_atual_global[0].second);
                angulo_alvo_rad = atan2f(ay - py, ax - px);
            } else {
                angulo_alvo_rad = 90.0f * ((float)M_PI / 180.0f);
            }
            mutex_exit(&mutex_rota);
        }
        float erro = angulo_alvo_rad - yaw_atual_rad;
        while (erro > (float)M_PI) erro -= 2.0f * (float)M_PI;
        while (erro < -(float)M_PI) erro += 2.0f * (float)M_PI;

        if (fabsf(erro) < 0.05f) {
            set_motores(0, 0);
            estado_corrida++;
        } else {
            int s = (erro > 0) ? 1 : -1;
            set_motores(-s * PWM_VARREDURA, s * PWM_VARREDURA);
        }
        return;
    }

    critical_section_enter_blocking(&cs_estado);
    float px = pos_x_global, py = pos_y_global, yaw = yaw_global;
    critical_section_exit(&cs_estado);

    // A rota só é lida com o mutex: o Core 1 pode substituí-la a qualquer momento
    mutex_enter_blocking(&mutex_rota);
    if (rota_atual_global.empty() || idx_rota_global >= rota_atual_global.size() || flag_recalcular_rota) {
        mutex_exit(&mutex_rota);
        erro_dist_global = 0.0f;
        erro_ang_global = 0.0f;
        set_motores(0, 0);
        return;
    }
    {
        float e_dist = 0.0f, e_ang = 0.0f, e_lateral = 0.0f;
        size_t idx_local = idx_rota_global;
        calcular_erro_rota_otimizado(px, py, yaw, rota_atual_global, idx_local, e_dist, e_ang, e_lateral);
        idx_rota_global = idx_local;
        erro_dist_global = e_dist;
        erro_ang_global = e_ang;
        if (e_lateral > 150.0f) flag_recalcular_rota = true;

        float fx = grid_to_coord(rota_atual_global.back().first);
        float fy = grid_to_coord(rota_atual_global.back().second);
        if (sqrtf(powf(fx - px, 2) + powf(fy - py, 2)) < 60.0f) {
            set_motores(0, 0);
            idx_rota_global = rota_atual_global.size();
        } else {
            float d_dist = e_dist - ultimo_erro_dist;
            float d_ang = e_ang - ultimo_erro_ang;
            ultimo_erro_dist = e_dist;
            ultimo_erro_ang = e_ang;

            float v_linear = 0.0f;
            if (fabsf(e_ang) < 0.78f) v_linear = e_dist * KP_LINEAR + d_dist * KD_LINEAR;
            float w_angular = e_ang * KP_ANGULAR + d_ang * KD_ANGULAR;

            int pwm_esq = (int)(v_linear - w_angular);
            int pwm_dir = (int)(v_linear + w_angular);
            if (abs(pwm_esq) < 5) pwm_esq = 0;
            else if (abs(pwm_esq) < PWM_MIN_MOVER) pwm_esq = (pwm_esq > 0) ? PWM_MIN_MOVER : -PWM_MIN_MOVER;
            if (abs(pwm_dir) < 5) pwm_dir = 0;
            else if (abs(pwm_dir) < PWM_MIN_MOVER) pwm_dir = (pwm_dir > 0) ? PWM_MIN_MOVER : -PWM_MIN_MOVER;
            set_motores(saturar(pwm_esq, PWM_MAX_TESTE), saturar(pwm_dir, PWM_MAX_TESTE));
        }
    }
    mutex_exit(&mutex_rota);
}

// [MQTT] Modo manual: o dashboard envia -100..100 % de PWM_MAX_TESTE
static void controle_manual(uint32_t agora_ms) {
    // Diferença com sinal: o comando pode ter chegado (Core 1) depois de agora_ms ser lido
    if ((int32_t)(agora_ms - cmd_manual_ms) > (int32_t)TIMEOUT_MANUAL_MS) {   // perdeu o link: para
        set_motores(0, 0);
        return;
    }
    set_motores(cmd_pwm_esq * PWM_MAX_TESTE / 100, cmd_pwm_dir * PWM_MAX_TESTE / 100);
}

int main() {
    stdio_init_all();
    sleep_ms(2000);

    init_shared_sync();
    color_init();
    tof_init();
    motores_init();
    gpio_init(22);             // CS do PMW3901 em nível alto antes de usar o spi0,
    gpio_set_dir(22, GPIO_OUT);// para que ele não responda durante a calibração da IMU
    gpio_put(22, 1);
    imu_init();                // inicia o spi0 (modo 3, 1 MHz)
    bool pmw_ok = pmw_init();  // [MQTT] PMW3901 no mesmo spi0, CS em GP22

    pio_global = pio0;
    uint offset = pio_add_program(pio_global, &encoder_program);
    sm_dir = pio_claim_unused_sm(pio_global, true);
    sm_esq = pio_claim_unused_sm(pio_global, true);
    encoder_program_init(pio_global, sm_dir, offset, ENCODER_DIR_PIN_BASE);
    pio_sm_exec(pio_global, sm_dir, pio_encode_set(pio_x, 0));
    encoder_program_init(pio_global, sm_esq, offset, ENCODER_ESQ_PIN_BASE);
    pio_sm_exec(pio_global, sm_esq, pio_encode_set(pio_x, 0));

    struct repeating_timer timer_odometria;
    add_repeating_timer_ms(-10, odometria_timer_callback, NULL, &timer_odometria);

    multicore_launch_core1(core1_main);

    uint32_t last_sensor_read = 0, last_color_read = 0, last_imu_read_ms = 0;
    uint64_t last_imu_time_us = to_us_since_boot(get_absolute_time());
    uint16_t dist[NUM_TOF_SENSORES] = {4000, 1300, 1300, 1300, 1300};
    uint16_t c = 0, r = 0, g = 0, b = 0;
    uint8_t modo_anterior = MODO_PARADO;

    while (true) {
        uint32_t current_time = to_ms_since_boot(get_absolute_time());

        // 1. IMU a 500 Hz (yaw por integração do giroscópio)
        if (current_time - last_imu_read_ms >= 2) {
            uint64_t agora_us = to_us_since_boot(get_absolute_time());
            float dt = (agora_us - last_imu_time_us) / 1000000.0f;
            last_imu_time_us = agora_us;
            float yaw_lido = 0.0f;
            imu_update(dt, yaw_lido);

            critical_section_enter_blocking(&cs_estado);
            yaw_global = yaw_lido + 90.0f;
            while (yaw_global > 180.0f) yaw_global -= 360.0f;
            while (yaw_global < -180.0f) yaw_global += 360.0f;
            critical_section_exit(&cs_estado);
            last_imu_read_ms = current_time;
        }

        // 2. ToF, aceleração XY e fluxo óptico XY a 100 Hz
        if (current_time - last_sensor_read >= 10) {
            tof_update(dist);
            float ax = 0.0f, ay = 0.0f;
            imu_read_accel_xy(ax, ay);
            int16_t pdx = 0, pdy = 0;
            if (pmw_ok) pmw_read_motion(pdx, pdy);

            mutex_enter_blocking(&mutex_sensores);
            for (int i = 0; i < NUM_TOF; i++) dist_tof_global[i] = dist[i];
            dist_l1x_global = dist[0];   // mantém as variáveis usadas no mapeamento
            dist_s1_global = dist[1];
            dist_s2_global = dist[2];
            acc_x_global = ax;
            acc_y_global = ay;
            pmw_dx_total_global += pdx;
            pmw_dy_total_global += pdy;
            pmw_x_mm_global = pmw_contagens_para_mm(pmw_dx_total_global, PMW_ALTURA_MM);
            pmw_y_mm_global = pmw_contagens_para_mm(pmw_dy_total_global, PMW_ALTURA_MM);
            mutex_exit(&mutex_sensores);
            last_sensor_read = current_time;
        }

        // 3. Sensor de cor a 40 Hz
        if (current_time - last_color_read >= 25) {
            color_update(c, r, g, b);
            mutex_enter_blocking(&mutex_sensores);
            cor_rgbc_global[0] = r; cor_rgbc_global[1] = g;
            cor_rgbc_global[2] = b; cor_rgbc_global[3] = c;
            placa_amarela_global = detectar_placa_amarela(c, r, g, b);
            mutex_exit(&mutex_sensores);
            last_color_read = current_time;
        }

        // 4. Controle a 100 Hz conforme o modo escolhido no dashboard
        if (current_time - last_control_update >= 10) {
            uint8_t modo = modo_global;
            if (modo == MODO_AUTO && modo_anterior != MODO_AUTO) {
                estado_corrida = 0;            // ao (re)entrar no modo autônomo, refaz a varredura
                flag_recalcular_rota = true;   // e recalcula a rota a partir da posição atual
            }
            modo_anterior = modo;
            switch (modo) {
                case MODO_AUTO:   controle_autonomo(); break;
                case MODO_MANUAL: controle_manual(current_time); break;
                default:          set_motores(0, 0); break;
            }
            last_control_update = current_time;
        }
    }
    return 0;
}
