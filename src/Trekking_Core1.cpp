// ============================================================================
// Trekking_Core1.cpp -- Núcleo 1: mapeamento, A* e comunicação MQTT
// ----------------------------------------------------------------------------
// Baseado em src/Trekking_Core1.cpp do repositório MiniTrekking. O servidor
// HTTP em modo ponto de acesso foi substituído por um cliente MQTT em modo
// estação, que publica a telemetria e recebe comandos do dashboard Node-RED.
// ============================================================================
#include <cstring>
#include "pico/stdlib.h"
#include "shared_data.h"
#include "mapeamento.h"
#include "navegacao.h"
#include "mqtt_robo.h"

void core1_main() {
    // Wi-Fi em modo estação + cliente MQTT (substitui wifi_init_ap)
    while (!mqtt_robo_wifi_conectar()) {
        sleep_ms(3000);   // tenta novamente até encontrar a rede
    }

    uint32_t last_map_update = 0;
    bool amarela_anterior = false;
    bool alvo_anunciado = false;

    while (true) {
        uint32_t current_time = to_ms_since_boot(get_absolute_time());

        // 1. ATUALIZAÇÃO DO MAPA (a cada 100 ms) -- lógica original
        if (current_time - last_map_update >= 100) {
            critical_section_enter_blocking(&cs_estado);
            float rob_x = pos_x_global;
            float rob_y = pos_y_global;
            float rob_yaw = yaw_global;
            critical_section_exit(&cs_estado);

            mutex_enter_blocking(&mutex_sensores);
            uint16_t tof[NUM_TOF];
            for (int i = 0; i < NUM_TOF; i++) tof[i] = dist_tof_global[i];
            bool amarela = placa_amarela_global;
            mutex_exit(&mutex_sensores);

            // Ângulo de cada sensor e alcance usado no raycasting
            const float ang[NUM_TOF] = {0.0f, (float)M_PI / 6.0f, -(float)M_PI / 6.0f,
                                        (float)M_PI / 2.0f, -(float)M_PI / 2.0f};
            const uint16_t alcance[NUM_TOF] = {3000, 1300, 1300, 1300, 1300};
            const float abertura[3] = {-0.131f, 0.0f, 0.131f};

            float yaw_rad = rob_yaw * ((float)M_PI / 180.0f);
            for (int s = 0; s < NUM_TOF; s++) {
                if (tof[s] == 0) continue;
                for (int i = 0; i < 3; i++) {
                    processar_leitura_tof(rob_x, rob_y, yaw_rad, tof[s], ang[s] + abertura[i], alcance[s]);
                }
            }

            mutex_enter_blocking(&mutex_rota);
            if (!rota_atual_global.empty() && verificar_rota_bloqueada(rota_atual_global)) {
                flag_recalcular_rota = true;
            }
            mutex_exit(&mutex_rota);

            // [MQTT] Eventos: borda de subida da placa amarela
            if (amarela && !amarela_anterior) {
                mqtt_robo_evento("placa_amarela");
            }
            amarela_anterior = amarela;

            last_map_update = current_time;
        }

        // 2. PLANEJADOR A* (acionado por flag; o alvo vem do dashboard)
        if (flag_recalcular_rota) {
            // Limpa a flag antes do A*: um novo alvo que chegue durante o cálculo não se perde
            flag_recalcular_rota = false;
            float alvo_x = alvo_x_global, alvo_y = alvo_y_global;
            critical_section_enter_blocking(&cs_estado);
            int gx0 = coord_to_grid(pos_x_global);
            int gy0 = coord_to_grid(pos_y_global);
            critical_section_exit(&cs_estado);

            auto nova_rota = calcular_A_star(gx0, gy0, coord_to_grid(alvo_x), coord_to_grid(alvo_y));
            mutex_enter_blocking(&mutex_rota);
            rota_atual_global = nova_rota;
            memset(rota_wifi_grid, 0, sizeof(rota_wifi_grid));
            for (auto const &p : rota_atual_global) rota_wifi_grid[p.first][p.second] = true;
            idx_rota_global = 0;     // a nova rota é seguida desde o início
            alvo_anunciado = false;
            mutex_exit(&mutex_rota);
        }

        // [MQTT] Evento de chegada ao alvo
        if (!alvo_anunciado && !rota_atual_global.empty() && erro_dist_global == 0.0f
            && modo_global == MODO_AUTO) {
            critical_section_enter_blocking(&cs_estado);
            float dx = pos_x_global - alvo_x_global, dy = pos_y_global - alvo_y_global;
            critical_section_exit(&cs_estado);
            // O A* mira o centro da célula do mapa: tolera 60 mm + uma célula (50 mm)
            const float raio = 60.0f + MAP_RESOLUTION_MM;
            if (dx * dx + dy * dy < raio * raio) {
                mqtt_robo_evento("alvo_atingido");
                alvo_anunciado = true;
            }
        }

        // 3. MQTT: reconexão e telemetria a 5 Hz
        mqtt_robo_tarefa(current_time);

        sleep_ms(10);   // respiro para a pilha lwIP em segundo plano
    }
}
