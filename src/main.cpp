#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "task.h"
#include "task_handles.h"
#include "tasks.h"
#include "shared_data.h"
#include "odometry.h"
#include "sensor_cor.h"
#include "sensor_TOF.h"
#include "sensor_IMU.h"
#include "motors.h"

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

    // Initialize PIO and encoders
    odometria_init();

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

    xTaskCreate(
        odometry_task,
        "Odometry",
        1024,
        NULL,
        5,
        NULL
    );

    // Start the SMP scheduler
    vTaskStartScheduler();

    // Reaching this point indicates scheduler failure.
    while (true) {}
}