#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <FreeRTOS.h>
#include <task.h>

#include <bflb_platform.h>
#include <bl702_glb.h>
#include <hal_gpio.h>
#include <shell.h>
#include <usb_stdio.h>

#include "m0s_ai_engine.h"
#include "m0s_audio_mel.h"
#include "m0s_ble.h"
#include "m0s_display.h"
#include "m0s_imu.h"
#include "m0s_pins.h"

#if defined(AI_ENABLE_BLE)
extern uint8_t _heap_start;
extern uint8_t _heap_size;
static HeapRegion_t s_heap_regions[] = {
    { &_heap_start, (unsigned int)&_heap_size },
    { NULL, 0 },
};
#else
#define AIREKA_FREERTOS_HEAP_SIZE (8 * 1024)
static uint8_t s_freertos_heap[AIREKA_FREERTOS_HEAP_SIZE];
static HeapRegion_t s_heap_regions[] = {
    { s_freertos_heap, AIREKA_FREERTOS_HEAP_SIZE },
    { NULL, 0 },
};
#endif

static uint8_t        s_mel_win[M0S_MEL_FRAMES * M0S_MEL_BINS];
static uint8_t        s_imu_win[M0S_IMU_WINDOW_LEN * M0S_IMU_AXES];
static volatile bool  s_stream_telemetry = false;
static volatile bool  s_bench_requested  = false;

/* ==================== Interactive USB-CDC Shell Commands ==================== */

static int cmd_ai_status(int argc, char **argv)
{
    (void)argc; (void)argv;
    m0s_ai_result_t ai;
    m0s_imu_sample_t imu;
    m0s_audio_status_t aud;
    m0s_ai_get_last_result(&ai);
    m0s_imu_get_latest(&imu);
    m0s_audio_get_status(&aud);

    printf("\r\n[AIreka-Tinymaix Status]\r\n");
    printf("  Mode      : %d (%s) | Model: %s (%s)\r\n",
           (int)ai.mode, m0s_ai_mode_name(ai.mode), ai.model_name ? ai.model_name : "-",
           ai.loaded ? "LOADED" : "UNLOADED");
    printf("  Tensor    : in=%ux%ux%u -> out=%u | Flash=%lu B | RAM_buf=%lu B\r\n",
           ai.in_h, ai.in_w, ai.in_c, ai.out_c,
           (unsigned long)ai.flash_bytes, (unsigned long)ai.ram_buf_bytes);
    printf("  Last Pred : [%d] %s (%.1f%%) | Latency=%lu us | Runs=%lu\r\n",
           ai.top_class, ai.top_label ? ai.top_label : "-",
           (double)(ai.top_prob * 100.0f),
           (unsigned long)ai.infer_us, (unsigned long)ai.infer_count);
    printf("  IMU       : %s @ 0x%02x | A=(%+.2f, %+.2f, %+.2f)g G=(%+.1f, %+.1f, %+.1f)dps\r\n",
           m0s_imu_chip_name(imu.chip), imu.i2c_addr,
           (double)imu.ax_g, (double)imu.ay_g, (double)imu.az_g,
           (double)imu.gx_dps, (double)imu.gy_dps, (double)imu.gz_dps);
    printf("  Audio Mic : %s (16kHz, 40-Mel) | frames=%lu peak=%d rms=%.3f\r\n",
           aud.initialized ? "READY" : "OFF",
           (unsigned long)aud.frames_captured, (int)aud.peak_pcm, (double)aud.rms_norm);
    printf("  UI / BLE  : Display=%s | BLE=%s\r\n",
           m0s_display_is_lcd_enabled() ? "0.96\" LCD" : "RGB LED",
           m0s_ble_is_connected() ? "CONNECTED" : "ADVERTISING/IDLE");
    return 0;
}
SHELL_CMD_EXPORT_ALIAS(cmd_ai_status, ai_status, Show AIreka-Tinymaix status and sensor telemetry);

static int cmd_ai_mode(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: ai_mode <kws|imu|mnist|maixhub|0..3>\r\n");
        return 0;
    }
    const char *m = argv[1];
    m0s_ai_mode_t target = AI_MODE_IMU;
    if (strcmp(m, "0") == 0 || strcasecmp(m, "kws") == 0) target = AI_MODE_KWS;
    else if (strcmp(m, "1") == 0 || strcasecmp(m, "imu") == 0) target = AI_MODE_IMU;
    else if (strcmp(m, "2") == 0 || strcasecmp(m, "mnist") == 0) target = AI_MODE_MNIST;
    else if (strcmp(m, "3") == 0 || strcasecmp(m, "maixhub") == 0 || strcasecmp(m, "custom") == 0) target = AI_MODE_MAIXHUB;
    else {
        printf("Unknown mode '%s'\r\n", m);
        return -1;
    }
    int rc = m0s_ai_set_mode(target);
    printf("Switched mode -> %s (rc=%d)\r\n", m0s_ai_mode_name(target), rc);
    return 0;
}
SHELL_CMD_EXPORT_ALIAS(cmd_ai_mode, ai_mode, Switch active TinyMaix model: kws | imu | mnist | maixhub);

static int cmd_ai_bench(int argc, char **argv)
{
    (void)argc; (void)argv;
    s_bench_requested = true;
    return 0;
}
SHELL_CMD_EXPORT_ALIAS(cmd_ai_bench, ai_bench, Run TinyMaix benchmark & accuracy self-test across all models);

static int cmd_ai_stream(int argc, char **argv)
{
    if (argc >= 2) {
        s_stream_telemetry = (atoi(argv[1]) != 0);
    } else {
        s_stream_telemetry = !s_stream_telemetry;
    }
    printf("Live JSON telemetry stream: %s\r\n", s_stream_telemetry ? "ON" : "OFF");
    return 0;
}
SHELL_CMD_EXPORT_ALIAS(cmd_ai_stream, ai_stream, Toggle continuous JSON inference streaming on USB-CDC);

static int cmd_imu_read(int argc, char **argv)
{
    int count = (argc >= 2) ? atoi(argv[1]) : 10;
    if (count < 1) count = 1;
    if (count > 500) count = 500;
    printf("t_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,pitch_deg,roll_deg\r\n");
    for (int i = 0; i < count; i++) {
        m0s_imu_sample_t s;
        m0s_imu_get_latest(&s);
        printf("%lu,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.1f,%.1f\r\n",
               (unsigned long)(bflb_platform_get_time_ms()),
               (double)s.ax_g, (double)s.ay_g, (double)s.az_g,
               (double)s.gx_dps, (double)s.gy_dps, (double)s.gz_dps,
               (double)s.pitch_deg, (double)s.roll_deg);
        if (i + 1 < count) vTaskDelay(pdMS_TO_TICKS(20));
    }
    return 0;
}
SHELL_CMD_EXPORT_ALIAS(cmd_imu_read, imu_read, Print N CSV samples from onboard 6-axis IMU);

static int cmd_mic_spec(int argc, char **argv)
{
    (void)argc; (void)argv;
    static const char k_bars[] = " .:-=+*#%@";
    m0s_audio_status_t st;
    m0s_audio_get_status(&st);
    printf("Mic Peak=%d RMS=%.4f | 40-Bin Log-Mel:\r\n[", (int)st.peak_pcm, (double)st.rms_norm);
    for (int i = 0; i < M0S_MEL_BINS; i++) {
        int idx = (st.last_mel_row[i] * 9) / 255;
        putchar(k_bars[idx]);
    }
    printf("]\r\n");
    return 0;
}
SHELL_CMD_EXPORT_ALIAS(cmd_mic_spec, mic_spec, Display live 40-bin Log-Mel spectrum from GPIO17 microphone);

static int cmd_lcd_mode(int argc, char **argv)
{
    bool en = (argc >= 2) ? (atoi(argv[1]) != 0) : !m0s_display_is_lcd_enabled();
    m0s_display_set_lcd_enabled(en);
    printf("Display mode -> %s\r\n", en ? "0.96\" ST7735S LCD" : "Onboard RGB LED");
    return 0;
}
SHELL_CMD_EXPORT_ALIAS(cmd_lcd_mode, lcd_mode, Switch GPIO23-25 between 0.96in ST7735S LCD (1) and RGB LED (0));

static int cmd_tmdl_info(int argc, char **argv)
{
    (void)argc; (void)argv;
    m0s_tmdl_slot_hdr_t hdr;
    const uint8_t *xip = NULL;
    if (!m0s_ai_slot_valid(&hdr, &xip)) {
        printf("MaixHub XIP Flash Slot (0x%08lx): EMPTY\r\n", (unsigned long)M0S_TMDL_FLASH_ADDR);
        return 0;
    }
    printf("MaixHub XIP Flash Slot (0x%08lx -> XIP %p):\r\n", (unsigned long)M0S_TMDL_FLASH_ADDR, (const void *)xip);
    printf("  Name='%s' Size=%lu B CRC32=0x%08lx Task=%s Classes=%u Mean=%.2f Std=%.2f\r\n",
           hdr.name, (unsigned long)hdr.tmdl_size, (unsigned long)hdr.tmdl_crc32,
           hdr.task == MAIXHUB_TASK_FOMO ? "FOMO" : "Classify",
           (unsigned)hdr.class_num, (double)hdr.mean, (double)hdr.std);
    printf("  Labels='%s'\r\n", hdr.labels_csv);
    tm_stat((tm_mdlbin_t *)xip);
    return 0;
}
SHELL_CMD_EXPORT_ALIAS(cmd_tmdl_info, tmdl_info, Inspect persistent MaixHub .tmdl model in XIP Flash);

static int cmd_tmdl_upload(int argc, char **argv)
{
    /* tmdl_upload <size> <crc32_hex> [cls|fomo] [name] [labels_csv] [mean] [std] */
    if (argc < 3) {
        printf("Usage: tmdl_upload <size> <crc32_hex> [cls|fomo] [name] [labels_csv] [mean] [std]\r\n");
        return -1;
    }
    uint32_t sz = (uint32_t)strtoul(argv[1], NULL, 0);
    uint32_t crc = (uint32_t)strtoul(argv[2], NULL, 0);
    maixhub_task_t task = (argc >= 4 && strcasecmp(argv[3], "fomo") == 0) ? MAIXHUB_TASK_FOMO : MAIXHUB_TASK_CLASSIFY;
    const char *name = (argc >= 5) ? argv[4] : "MaixHub";
    const char *labels = (argc >= 6) ? argv[5] : "class0,class1";
    float mean = (argc >= 7) ? (float)atof(argv[6]) : 128.0f;
    float std  = (argc >= 8) ? (float)atof(argv[7]) : 1.0f;

    int rc = m0s_ai_begin_usb_upload(sz, crc, task, mean, std, name, labels);
    if (rc != 0) {
        printf("ERR_BEGIN %d\r\n", rc);
        return rc;
    }
    printf("READY_BINARY %lu\r\n", (unsigned long)sz);
    return 0;
}
SHELL_CMD_EXPORT_ALIAS(cmd_tmdl_upload, tmdl_upload, Upload MaixHub .tmdl binary into XIP Flash over USB-CDC);

/* ==================== Main Multi-Sensor TinyMaix FreeRTOS Task ==================== */

static void aireka_ai_task(void *pvParameters)
{
    (void)pvParameters;

    gpio_set_mode(M0S_BTN_PIN, GPIO_INPUT_PP_MODE);

    int imu_rc = m0s_imu_init();
    int aud_rc = m0s_audio_init();
    m0s_display_init(true);
    m0s_ai_init();
    m0s_ble_init();

    printf("\r\n========================================================\r\n");
    printf("  AIreka-Tinymaix OS v1.0 — Sipeed M0sense (BL702 RV32F)\r\n");
    printf("  IMU=%s | Mic=%s | FlashSlot=0x%08lx\r\n",
           imu_rc == 0 ? "OK" : "NONE",
           aud_rc == 0 ? "16kHz-40Mel" : "ERR",
           (unsigned long)M0S_TMDL_FLASH_ADDR);
    printf("  Type 'help' or 'ai_status' / 'ai_bench' on USB-CDC\r\n");
    printf("========================================================\r\n");

    m0s_ai_run_self_test();

    /* Default to IMU if present, else KWS */
    m0s_imu_sample_t imu_st;
    m0s_imu_get_latest(&imu_st);
    m0s_ai_set_mode(imu_st.present ? AI_MODE_IMU : AI_MODE_KWS);

    bool btn_prev = false;
    uint32_t btn_hold_ticks = 0;
    bool btn_long_handled = false;
    uint32_t tick_cnt = 0;

    for (;; vTaskDelay(pdMS_TO_TICKS(20))) {
        tick_cnt++;

        /* 1. Service binary .tmdl USB upload if active */
        if (m0s_ai_poll_usb_upload_complete()) {
            continue;
        }
        if (s_bench_requested) {
            s_bench_requested = false;
            m0s_ai_run_self_test();
        }

        /* 2. Drain pending 16 kHz microphone DMA frames into 64x40 Log-Mel spectrogram */
        bool new_audio = false;
        while (m0s_audio_process_pending()) {
            new_audio = true;
        }

        /* 3. Sample 6-axis IMU at 50 Hz (every 20 ms tick) */
        m0s_imu_poll(&imu_st);

        /* 4. Handle User Button (GPIO 2): short press -> next AI mode; long press -> LCD/LED toggle */
        bool btn_now = (gpio_read(M0S_BTN_PIN) == 0);
        if (btn_now && btn_prev) {
            btn_hold_ticks++;
            if (btn_hold_ticks == 45 && !btn_long_handled) { /* ~900 ms */
                btn_long_handled = true;
                bool next_lcd = !m0s_display_is_lcd_enabled();
                m0s_display_set_lcd_enabled(next_lcd);
                printf("[BTN] Display -> %s\r\n", next_lcd ? "LCD" : "RGB LED");
            }
        } else if (!btn_now && btn_prev) {
            if (!btn_long_handled && btn_hold_ticks >= 1) {
                m0s_ai_mode_t next = (m0s_ai_mode_t)((m0s_ai_get_mode() + 1) % AI_MODE_COUNT);
                if (next == AI_MODE_MAIXHUB && !m0s_ai_slot_valid(NULL, NULL)) {
                    next = (m0s_ai_mode_t)((next + 1) % AI_MODE_COUNT);
                }
                m0s_ai_set_mode(next);
                printf("[BTN] Mode -> %s\r\n", m0s_ai_mode_name(next));
            }
            btn_hold_ticks = 0;
            btn_long_handled = false;
        }
        btn_prev = btn_now;

        /* 5. Run TinyMaix inference every ~160 ms (8 ticks) */
        if ((tick_cnt % 8) == 0) {
            m0s_ai_mode_t mode = m0s_ai_get_mode();
            m0s_ai_result_t res;
            int irc = -1;

            if (mode == AI_MODE_KWS && (new_audio || tick_cnt > 0)) {
                m0s_audio_get_mel_window(s_mel_win);
                irc = m0s_ai_infer_u8(s_mel_win, sizeof(s_mel_win), &res);
            } else if (mode == AI_MODE_IMU) {
                m0s_imu_get_window_u8(s_imu_win);
                irc = m0s_ai_infer_u8(s_imu_win, sizeof(s_imu_win), &res);
            } else if (mode == AI_MODE_MNIST) {
                irc = m0s_ai_infer_u8(m0s_ai_get_demo_mnist(), 28 * 28, &res);
            } else if (mode == AI_MODE_MAIXHUB) {
                m0s_ai_get_last_result(&res);
                uint32_t need = (uint32_t)res.in_h * res.in_w * res.in_c;
                if (need == sizeof(s_mel_win)) {
                    m0s_audio_get_mel_window(s_mel_win);
                    irc = m0s_ai_infer_u8(s_mel_win, sizeof(s_mel_win), &res);
                } else if (need == sizeof(s_imu_win)) {
                    m0s_imu_get_window_u8(s_imu_win);
                    irc = m0s_ai_infer_u8(s_imu_win, sizeof(s_imu_win), &res);
                } else if (need <= sizeof(s_mel_win)) {
                    m0s_audio_get_mel_window(s_mel_win);
                    irc = m0s_ai_infer_u8(s_mel_win, need, &res);
                }
            }

            if (irc == 0) {
                m0s_audio_status_t aud_st;
                m0s_audio_get_status(&aud_st);
                m0s_display_render(&res, &imu_st, &aud_st);
                m0s_ble_notify_result(&res, &imu_st);

                if (s_stream_telemetry) {
                    printf("{\"mode\":\"%s\",\"cls\":%d,\"label\":\"%s\",\"prob\":%.3f,\"us\":%lu,\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,\"rms\":%.3f}\r\n",
                           m0s_ai_mode_name(res.mode), res.top_class,
                           res.top_label ? res.top_label : "-",
                           (double)res.top_prob, (unsigned long)res.infer_us,
                           (double)imu_st.ax_g, (double)imu_st.ay_g, (double)imu_st.az_g,
                           (double)aud_st.rms_norm);
                }
            }
        }
    }
}

int aireka_app_entry(void)
{
    bflb_platform_init(0);

#ifdef M0SENSE_USE_USBSTDIO
    usb_stdio_init();
#endif

    vPortDefineHeapRegions(s_heap_regions);

    static StaticTask_t s_ai_tcb;
    static StackType_t  s_ai_stack[1536]; /* 6 KB task stack */
    xTaskCreateStatic(aireka_ai_task, "aireka_ai", 1536, NULL, configMAX_PRIORITIES - 2, s_ai_stack, &s_ai_tcb);

    vTaskStartScheduler();
    while (1) {
        __WFI();
    }
    return 0;
}
