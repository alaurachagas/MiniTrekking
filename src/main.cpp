#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "task.h"
#include "task_handles.h"
#include "tasks.h"
#include "shared_data.h"

int main()
{
    stdio_init_all();

    sleep_ms(2000);

    // Initialize shared synchronization
    init_shared_sync();

    // Initialize hardware
    color_init();
    tof_init();
    motores_init();
    imu_init();

    // Initialize encoder PIO
    pio_global = pio0;

    uint offset = pio_add_program(
        pio_global,
        &encoder_program
    );

    sm_dir = pio_claim_unused_sm(pio_global, true);
    sm_esq = pio_claim_unused_sm(pio_global, true);

    encoder_program_init(
        pio_global, sm_dir, offset,
        ENCODER_DIR_PIN_BASE
    );

    encoder_program_init(
        pio_global, sm_esq, offset,
        ENCODER_ESQ_PIN_BASE
    );

    pio_sm_exec(pio_global, sm_dir, pio_encode_set(pio_x, 0));
    pio_sm_exec(pio_global, sm_esq, pio_encode_set(pio_x, 0));

    // Create tasks

    xTaskCreate(
        imu_task,
        "IMU",
        512,
        NULL,
        5,
        NULL
    );

    xTaskCreate(
        tof_task,
        "ToF",
        512,
        NULL,
        4,
        NULL
    );

    xTaskCreate(
        color_task,
        "Color",
        512,
        NULL,
        2,
        NULL
    );

    xTaskCreate(
        control_task,
        "Control",
        1024,
        NULL,
        5,
        NULL
    );

    xTaskCreate(
        mapping_task,
        "Mapping",
        2048,
        NULL,
        2,
        NULL
    );

    xTaskCreate(
        path_planning_task,
        "AStar",
        4096,
        NULL,
        2,
        &path_planning_handle
    );

    xTaskCreate(
        wifi_init_task,
        "WiFiInit",
        1024,
        NULL,
        2,
        NULL
    );

    // Start the SMP scheduler
    vTaskStartScheduler();

    // Reaching this point indicates scheduler failure.
    while (true) {}
}