#include <stdio.h>
#include "pico/stdlib.h"
#include "sensor_TOF.h"
#include "mqtt_robo.h"
#include "mqtt_config.h"

static const char* status_texto(uint8_t st) {
    switch (st) {
        case 0:  return "OK      ";
        case 1:  return "RUIDO   ";
        case 2:  return "ABERTO  ";
        case 4:  return "FORA_RNG";
        case 7:  return "WRAP_IGN";
        default: return "AGUARD  ";
    }
}

int main() {
    stdio_init_all();
    // Espera o monitor serial por até 3 s (para ver o diagnóstico), mas não trava
    // se o robô estiver rodando sem cabo USB.
    absolute_time_t limite_usb = make_timeout_time_ms(3000);
    while (!stdio_usb_connected() && !time_reached(limite_usb)) {
        sleep_ms(100);
    }
    sleep_ms(500);

    printf("\n--- 4x ToF VL53L1X + MQTT ---\n");
    tof_init();

    bool algum_ativo = false;
    for (int i = 0; i < NUM_TOF; i++) {
        if (tof_esta_ativo(i)) {
            algum_ativo = true;
        }
    }
    if (!algum_ativo) {
        printf("\n[AVISO] Nenhum sensor foi iniciado; o MQTT segue ativo e publica os ToF como inativos.\n");
    }

    // Wi-Fi (estação) + MQTT: a conexão ocorre em segundo plano, sem travar os sensores
    bool rede_ok = mqtt_robo_init();

    printf("\nIniciando leituras em 2 segundos...\n");
    sleep_ms(2000);

    uint16_t dist_tof[NUM_TOF] = {TOF_MAX_DIST_MM, TOF_MAX_DIST_MM, TOF_MAX_DIST_MM, TOF_MAX_DIST_MM};
    uint32_t last_sensor_read = 0;
    uint32_t last_terminal_print = 0;

    while (true) {
        uint32_t current_time = to_ms_since_boot(get_absolute_time());

        // 1. Polling não-bloqueante dos ToF a cada 10 ms
        if (current_time - last_sensor_read >= 10) {
            tof_update(dist_tof);
            last_sensor_read = current_time;
        }

        // 2. MQTT: mantém Wi-Fi e broker conectados, executa comandos e publica a telemetria
        if (rede_ok) {
            mqtt_robo_tarefa(current_time, dist_tof);
        }

        // 3. Terminal a cada 200 ms
        if (current_time - last_terminal_print >= 200) {
            printf("\033[H\033[J");
            printf("=== 4x ToF VL53L1X + MQTT ===\n");
            printf("Wi-Fi: %-12s | Broker %s: %s\n",
                   mqtt_robo_wifi_ok() ? "conectado" : "desconectado",
                   MQTT_BROKER_IP,
                   mqtt_robo_conectado() ? "conectado" : "desconectado");
            for (int i = 0; i < NUM_TOF; i++) {
                if (!tof_esta_ativo(i)) {
                    printf("%s (0x%02X): [INATIVO - falhou no boot]\n",
                           tof_get_nome(i), tof_get_endereco(i));
                    continue;
                }
                TofDebugInfo d = tof_get_debug(i);
                printf("%s (0x%02X): %4u mm | Bruta: %4u mm | St: %u (%s) | Sig: %4u | Amb: %4u\n",
                       tof_get_nome(i), tof_get_endereco(i), dist_tof[i], d.dist_bruta,
                       d.status, status_texto(d.status), d.sig_spad, d.ambient);
            }
            printf("============================================\n");
            last_terminal_print = current_time;
        }

        sleep_ms(1);   // respiro para a pilha lwIP em segundo plano
    }

    return 0;
}
