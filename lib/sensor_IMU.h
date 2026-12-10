#pragma once
#include <cstdint>

void imu_init();
void imu_update(float dt, float &yaw);
// [MQTT] Aceleração nos eixos X e Y do robô, sem a parcela estática (m/s^2)
void imu_read_accel_xy(float &ax, float &ay);
