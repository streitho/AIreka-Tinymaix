#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "m0s_ai_engine.h"
#include "m0s_imu.h"

int  m0s_ble_init(void);
bool m0s_ble_is_connected(void);
void m0s_ble_notify_result(const m0s_ai_result_t *ai, const m0s_imu_sample_t *imu);
