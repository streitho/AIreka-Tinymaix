#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "tinymaix.h"
#include "fomo.h"

typedef enum {
    AI_MODE_KWS = 0,       /* 16 kHz Audio Mic -> 64x40x1 Mel -> TinyMaix KWS */
    AI_MODE_IMU = 1,       /* 50 Hz 6-Axis IMU -> 32x6x1      -> TinyMaix Gesture CNN */
    AI_MODE_MNIST = 2,     /* 28x28x1 Digit Classifier & Benchmark */
    AI_MODE_MAIXHUB = 3,   /* User MaixHub .tmdl in XIP Flash slot (0x00070000) */
    AI_MODE_COUNT = 4,
} m0s_ai_mode_t;

typedef enum {
    MAIXHUB_TASK_CLASSIFY = 0,
    MAIXHUB_TASK_FOMO     = 1,
} maixhub_task_t;

/* 256-byte persistent Flash header at 0x00070000 (followed by 8-byte aligned .tmdl at 0x00070100) */
#define M0S_SLOT_MAGIC  (0x4B524941UL) /* 'AIRK' */

typedef struct {
    uint32_t magic;
    uint32_t tmdl_size;
    uint32_t tmdl_crc32;
    uint8_t  task;         /* maixhub_task_t */
    uint8_t  class_num;
    uint16_t reserved;
    float    mean;
    float    std;
    char     name[32];
    char     labels_csv[196];
} __attribute__((packed)) m0s_tmdl_slot_hdr_t;

typedef struct {
    m0s_ai_mode_t mode;
    bool          loaded;
    const char   *model_name;
    uint16_t      in_h, in_w, in_c;
    uint16_t      out_c;
    uint32_t      flash_bytes;
    uint32_t      ram_buf_bytes;
    int           top_class;
    const char   *top_label;
    float         top_prob;
    uint32_t      infer_us;
    uint32_t      infer_count;
    int           fomo_boxes;
    fomo_box_t    first_box;
} m0s_ai_result_t;

int           m0s_ai_init(void);
int           m0s_ai_set_mode(m0s_ai_mode_t mode);
m0s_ai_mode_t m0s_ai_get_mode(void);
const char   *m0s_ai_mode_name(m0s_ai_mode_t mode);

int           m0s_ai_infer_u8(const uint8_t *input_u8, uint32_t input_len, m0s_ai_result_t *out);
int           m0s_ai_run_self_test(void);
void          m0s_ai_get_last_result(m0s_ai_result_t *out);

/* MaixHub XIP Flash .tmdl slot inspection & USB-CDC binary programming */
bool          m0s_ai_slot_valid(m0s_tmdl_slot_hdr_t *hdr_out, const uint8_t **xip_tmdl_out);
int           m0s_ai_begin_usb_upload(uint32_t size, uint32_t crc32, maixhub_task_t task,
                                      float mean, float std, const char *name, const char *labels_csv);
bool          m0s_ai_poll_usb_upload_complete(void);

/* Built-in test MNIST digit for live demo / benchmark */
const uint8_t *m0s_ai_get_demo_mnist(void);
uint32_t       m0s_ai_crc32(const uint8_t *data, uint32_t len);
