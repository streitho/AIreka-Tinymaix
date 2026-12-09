#pragma once

#include <stdbool.h>
#include <stdint.h>

#define M0S_IMU_WINDOW_LEN  (32)
#define M0S_IMU_AXES        (6)

typedef enum {
    M0S_IMU_NONE = 0,
    M0S_IMU_QMI8658A,
    M0S_IMU_MSA301,
} m0s_imu_chip_t;

typedef struct {
    bool           present;
    m0s_imu_chip_t chip;
    uint8_t        i2c_addr;
    float          ax_g, ay_g, az_g;
    float          gx_dps, gy_dps, gz_dps;
    float          pitch_deg, roll_deg;
    float          acc_mag_g;
    uint32_t       samples_read;
} m0s_imu_sample_t;

int  m0s_imu_init(void);
bool m0s_imu_poll(m0s_imu_sample_t *out);
void m0s_imu_get_window_u8(uint8_t out_win[M0S_IMU_WINDOW_LEN * M0S_IMU_AXES]);
void m0s_imu_get_latest(m0s_imu_sample_t *out);
const char *m0s_imu_chip_name(m0s_imu_chip_t chip);
