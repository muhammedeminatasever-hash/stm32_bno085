#ifndef BNO085_PORT_H
#define BNO085_PORT_H

#include "main.h"
#include "sh2_err.h"
#include <stdint.h>

typedef struct {
    /* Linear acceleration (m/s^2, gravity removed) */
    float accel_x, accel_y, accel_z;

    /* Calibrated angular velocity (rad/s) */
    float gyro_x, gyro_y, gyro_z;

    /* 6-DoF Game Rotation Vector quaternion (x=i, y=j, z=k, w=real) */
    float quat_i, quat_j, quat_k, quat_real;

    /* Euler angles for Live Expressions observation (deg) */
    float roll_deg;
    float pitch_deg;
    float yaw_deg;

    /* Calibration accuracy (0: unreliable .. 3: high) */
    uint8_t accel_status;
    uint8_t gyro_status;
    uint8_t quat_status;

    /* 3-report frame sync & validity */
    uint8_t ready_mask;
    uint8_t frame_ready;
    uint8_t data_valid;
    uint8_t initialized;

    /* Diagnostic counters */
    uint32_t packet_count;
    uint32_t frame_count;
    uint32_t reset_count;
    int last_error;
} BNO085_Data_t;

extern volatile BNO085_Data_t bno;

int BNO085_Init(SPI_HandleTypeDef *hspi, TIM_HandleTypeDef *htim);
void BNO085_Process(void);
void BNO085_OnIntnExti(void);

#endif /* BNO085_PORT_H */
