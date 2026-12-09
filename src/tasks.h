#pragma once

#include "FreeRTOS.h"
#include "task.h"

// Sensor tasks
void imu_task(void *params);
void tof_task(void *params);
void color_task(void *params);

// Control tasks
void control_task(void *params);

// Navigation tasks
void mapping_task(void *params);
void path_planning_task(void *params);

// Networking
void wifi_init_task(void *params);
void odometry_task(void *params);