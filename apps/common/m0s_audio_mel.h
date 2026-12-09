#pragma once

#include <stdbool.h>
#include <stdint.h>

#define M0S_AUDIO_SR        (16000)
#define M0S_AUDIO_FRAME_N   (512)   /* 32 ms @ 16 kHz */
#define M0S_MEL_BINS        (40)
#define M0S_MEL_FRAMES      (64)    /* 64 * 32 ms = 2.048 s rolling spectrogram */

typedef struct {
    bool     initialized;
    uint32_t frames_captured;
    int16_t  peak_pcm;
    float    rms_norm;
    uint8_t  last_mel_row[M0S_MEL_BINS];
} m0s_audio_status_t;

int  m0s_audio_init(void);
bool m0s_audio_process_pending(void);
void m0s_audio_get_mel_window(uint8_t out_mel[M0S_MEL_FRAMES * M0S_MEL_BINS]);
void m0s_audio_get_status(m0s_audio_status_t *out);
