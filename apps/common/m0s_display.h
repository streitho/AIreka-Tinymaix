#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "m0s_ai_engine.h"
#include "m0s_audio_mel.h"
#include "m0s_imu.h"

void m0s_display_init(bool enable_lcd);
void m0s_display_set_lcd_enabled(bool enable_lcd);
bool m0s_display_is_lcd_enabled(void);
void m0s_display_render(const m0s_ai_result_t *ai,
                        const m0s_imu_sample_t *imu,
                        const m0s_audio_status_t *aud);
