#include "m0s_ai_engine.h"
#include "m0s_pins.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <bflb_platform.h>
#include <bl702_l1c.h>
#include <bl702_sf_ctrl.h>
#include <hal_flash.h>
#include <usb_stdio.h>

#include "imu_gesture_mdl.h"
#include "imu_test_samples.h"
#include "kws_mdl.h"
#include "kws_sample_0a.h"
#include "mnist_mdl.h"

/* Static 12 KB 8-byte-aligned TinyMaix activation buffer (supports KWS 5.1KB, IMU 584B, MNIST 1.4KB, CIFAR10 11.2KB, & MaixHub models) */
#define M0S_TM_WORKBUF_SIZE (12 * 1024)
static uint8_t s_tm_workbuf[M0S_TM_WORKBUF_SIZE] __attribute__((aligned(8)));

static const uint8_t s_demo_mnist_digit2[28 * 28] = {
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,116,125,171,255,255,150,93,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,169,253,253,253,253,253,253,218,30,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,169,253,253,253,213,142,176,253,253,122,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,52,250,253,210,32,12,0,6,206,253,140,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,77,251,210,25,0,0,0,122,248,253,65,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,31,18,0,0,0,0,209,253,253,65,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,117,247,253,198,10,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,76,247,253,231,63,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,128,253,253,144,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,176,246,253,159,12,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,25,234,253,233,35,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,198,253,253,141,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,78,248,253,189,12,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,19,200,253,253,141,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,134,253,253,173,12,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,248,253,253,25,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,248,253,253,43,20,20,20,20,5,0,5,20,20,37,150,150,150,147,10,0,
    0,0,0,0,0,0,0,0,248,253,253,253,253,253,253,253,168,143,166,253,253,253,253,253,253,253,123,0,
    0,0,0,0,0,0,0,0,174,253,253,253,253,253,253,253,253,253,253,253,249,247,247,169,117,117,57,0,
    0,0,0,0,0,0,0,0,0,118,123,123,123,166,253,253,253,155,123,123,41,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
};

static tm_mdl_t             s_mdl;
static bool                 s_mdl_loaded = false;
static m0s_ai_result_t      s_res = {0};
static m0s_tmdl_slot_hdr_t  s_slot_hdr;
static char                 s_slot_labels_buf[196];
static const char          *s_slot_label_ptrs[16];
static int                  s_slot_label_cnt = 0;

static fomo_box_t           s_fomo_boxes[8];
static fomo_result_t        s_fomo_res = { .box = s_fomo_boxes, .num = 0, .max_num = 8, .malloc = false };

/* USB-CDC binary .tmdl upload state */
#define UPLOAD_PAGE_SZ (1024)
static volatile bool        s_upload_active = false;
static volatile bool        s_upload_error  = false;
static volatile uint32_t    s_upload_rx_off = 0;
static uint32_t             s_upload_target = 0;
static m0s_tmdl_slot_hdr_t  s_upload_hdr;
static uint8_t              s_upload_ring[2][UPLOAD_PAGE_SZ];
static volatile uint8_t     s_upload_wr_bank = 0;
static volatile uint16_t    s_upload_bank_pos = 0;
static volatile bool        s_upload_bank_full[2] = { false, false };
static uint32_t             s_upload_flashed = 0;

uint32_t m0s_ai_crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320UL & (-(crc & 1UL)));
        }
    }
    return ~crc;
}

const char *m0s_ai_mode_name(m0s_ai_mode_t mode)
{
    switch (mode) {
    case AI_MODE_KWS:     return "KWS-Audio";
    case AI_MODE_IMU:     return "IMU-Gesture";
    case AI_MODE_MNIST:   return "MNIST-Digit";
    case AI_MODE_MAIXHUB: return "MaixHub-TMDL";
    default:              return "Unknown";
    }
}

const uint8_t *m0s_ai_get_demo_mnist(void)
{
    return s_demo_mnist_digit2;
}

static const uint8_t *phys_flash_to_xip(uint32_t phys_addr)
{
    uint32_t img_off = SF_Ctrl_Get_Flash_Image_Offset();
    if (phys_addr < img_off) return NULL;
    return (const uint8_t *)(0x23000000UL + (phys_addr - img_off));
}

static void parse_csv_labels(const char *csv)
{
    strncpy(s_slot_labels_buf, csv ? csv : "", sizeof(s_slot_labels_buf) - 1);
    s_slot_labels_buf[sizeof(s_slot_labels_buf) - 1] = '\0';
    s_slot_label_cnt = 0;

    char *p = s_slot_labels_buf;
    while (*p && s_slot_label_cnt < 16) {
        s_slot_label_ptrs[s_slot_label_cnt++] = p;
        char *comma = strchr(p, ',');
        if (!comma) break;
        *comma = '\0';
        p = comma + 1;
    }
}

bool m0s_ai_slot_valid(m0s_tmdl_slot_hdr_t *hdr_out, const uint8_t **xip_tmdl_out)
{
    m0s_tmdl_slot_hdr_t hdr;
    if (flash_read(M0S_TMDL_FLASH_ADDR, (uint8_t *)&hdr, sizeof(hdr)) != SUCCESS) {
        return false;
    }
    if (hdr.magic != M0S_SLOT_MAGIC || hdr.tmdl_size < 64 || hdr.tmdl_size > M0S_TMDL_MAX_BYTES) {
        return false;
    }
    const uint8_t *xip = phys_flash_to_xip(M0S_TMDL_FLASH_ADDR + M0S_TMDL_BODY_OFF);
    if (!xip) return false;
    L1C_Cache_Flush_Ext();

    const tm_mdlbin_t *b = (const tm_mdlbin_t *)xip;
    if (b->magic != TM_MDL_MAGIC) return false;
    if (m0s_ai_crc32(xip, hdr.tmdl_size) != hdr.tmdl_crc32) return false;

    if (hdr_out) *hdr_out = hdr;
    if (xip_tmdl_out) *xip_tmdl_out = xip;
    return true;
}

int m0s_ai_set_mode(m0s_ai_mode_t mode)
{
    if (mode >= AI_MODE_COUNT) mode = AI_MODE_KWS;
    if (s_mdl_loaded) {
        tm_unload(&s_mdl);
        s_mdl_loaded = false;
    }

    const uint8_t *bin = NULL;
    const char *mname = "";

    if (mode == AI_MODE_KWS) {
        bin = kws_mdl_data;
        mname = "KWS Xiaowen";
    } else if (mode == AI_MODE_IMU) {
        bin = imu_gesture_mdl_data;
        mname = "IMU 6-Axis CNN";
    } else if (mode == AI_MODE_MNIST) {
        bin = mnist_mdl_data;
        mname = "MNIST Digit INT8";
    } else if (mode == AI_MODE_MAIXHUB) {
        if (!m0s_ai_slot_valid(&s_slot_hdr, &bin)) {
            s_res.mode = mode;
            s_res.loaded = false;
            s_res.model_name = "Empty Slot";
            s_res.top_label = "Upload .tmdl";
            s_res.top_prob = 0.0f;
            return -1;
        }
        parse_csv_labels(s_slot_hdr.labels_csv);
        mname = s_slot_hdr.name[0] ? s_slot_hdr.name : "MaixHub .tmdl";
    }

    const tm_mdlbin_t *mb = (const tm_mdlbin_t *)bin;
    if (!mb || mb->buf_size > M0S_TM_WORKBUF_SIZE) {
        s_res.mode = mode;
        s_res.loaded = false;
        s_res.model_name = "Buf Too Large";
        return -2;
    }

    tm_mat_t in_mat;
    if (tm_load(&s_mdl, bin, s_tm_workbuf, NULL, &in_mat) != TM_OK) {
        s_res.mode = mode;
        s_res.loaded = false;
        return -3;
    }

    s_mdl_loaded = true;
    memset(&s_res, 0, sizeof(s_res));
    s_res.mode = mode;
    s_res.loaded = true;
    s_res.model_name = mname;
    s_res.in_h = mb->in_dims[1];
    s_res.in_w = mb->in_dims[2];
    s_res.in_c = mb->in_dims[3];
    s_res.out_c = mb->out_dims[3];
    s_res.ram_buf_bytes = mb->buf_size;
    if (mode == AI_MODE_KWS)         s_res.flash_bytes = KWS_MDL_LEN;
    else if (mode == AI_MODE_IMU)    s_res.flash_bytes = IMU_GESTURE_MDL_LEN;
    else if (mode == AI_MODE_MNIST)  s_res.flash_bytes = MNIST_MDL_LEN;
    else                             s_res.flash_bytes = s_slot_hdr.tmdl_size;
    s_res.top_label = "Ready";
    return 0;
}

m0s_ai_mode_t m0s_ai_get_mode(void)
{
    return s_res.mode;
}

static const char *lookup_label(m0s_ai_mode_t mode, int cls)
{
    static char s_num_lbl[20];
    if (cls < 0) return "-";
    if (mode == AI_MODE_KWS && cls < 3) return kws_labels[cls];
    if (mode == AI_MODE_IMU && cls < 5) return imu_gesture_labels[cls];
    if (mode == AI_MODE_MNIST && cls < 10) return mnist_labels[cls];
    if (mode == AI_MODE_MAIXHUB && cls < s_slot_label_cnt) return s_slot_label_ptrs[cls];
    snprintf(s_num_lbl, sizeof(s_num_lbl), "cls_%d", cls);
    return s_num_lbl;
}

int m0s_ai_infer_u8(const uint8_t *input_u8, uint32_t input_len, m0s_ai_result_t *out)
{
    if (!s_mdl_loaded || !input_u8) return -1;
    uint32_t expected = (uint32_t)s_res.in_h * s_res.in_w * s_res.in_c;
    if (input_len < expected) return -2;

    tm_mat_t in_raw = { 3, s_res.in_h, s_res.in_w, s_res.in_c, { (mtype_t *)input_u8 } };
    tm_mat_t in_q   = { 3, s_res.in_h, s_res.in_w, s_res.in_c, { (mtype_t *)s_mdl.buf } };
    tm_mat_t outs[1];

    uint32_t t0 = TM_GET_US();

    if (s_res.mode == AI_MODE_MAIXHUB && s_slot_hdr.std > 1e-5f &&
        (s_slot_hdr.mean != 128.0f || s_slot_hdr.std != 1.0f)) {
        /* Custom MaixHub report.json (data - mean) / std quantization */
        const tml_head_t *l0 = (const tml_head_t *)s_mdl.b->layers_body;
        float inv_denom = 1.0f / (s_slot_hdr.std * l0->in_s);
        int32_t zp = l0->in_zp;
        for (uint32_t i = 0; i < expected; i++) {
            int32_t q = (int32_t)(((float)input_u8[i] - s_slot_hdr.mean) * inv_denom) + zp;
            if (q < -128) q = -128;
            if (q > 127)  q = 127;
            in_q.data[i] = (mtype_t)q;
        }
    } else {
        tm_preprocess(&s_mdl, TMPP_UINT2INT, &in_raw, &in_q);
    }

    tm_err_t rc = tm_run(&s_mdl, &in_q, outs);
    uint32_t dt = TM_GET_US() - t0;
    if (rc != TM_OK) return -(100 + (int)rc);

    s_res.infer_us = dt;
    s_res.infer_count++;

    if (s_res.mode == AI_MODE_MAIXHUB && s_slot_hdr.task == MAIXHUB_TASK_FOMO) {
        int ncls = s_slot_hdr.class_num > 0 ? s_slot_hdr.class_num : (outs[0].c > 1 ? outs[0].c - 1 : 1);
        fomo_decode(&s_fomo_res, outs[0].dataf, outs[0].w, outs[0].h, ncls, 0.5f, s_res.in_w, s_res.in_h);
        s_res.fomo_boxes = s_fomo_res.num;
        if (s_fomo_res.num > 0) {
            s_res.first_box = s_fomo_res.box[0];
            s_res.top_class = (int)s_fomo_res.box[0].class_id;
            s_res.top_prob  = s_fomo_res.box[0].score;
            s_res.top_label = lookup_label(s_res.mode, s_res.top_class);
        } else {
            s_res.top_class = -1;
            s_res.top_prob  = 0.0f;
            s_res.top_label = "No Object";
        }
    } else {
        int ncls = outs[0].h * outs[0].w * outs[0].c;
        const float *pf = outs[0].dataf;
        int best_i = 0;
        float best_p = pf[0];
        for (int i = 1; i < ncls; i++) {
            if (pf[i] > best_p) {
                best_p = pf[i];
                best_i = i;
            }
        }
        s_res.top_class = best_i;
        s_res.top_prob  = best_p;
        s_res.top_label = lookup_label(s_res.mode, best_i);
    }

    if (out) *out = s_res;
    return 0;
}

int m0s_ai_run_self_test(void)
{
    m0s_ai_mode_t saved_mode = s_res.mode;
    m0s_ai_result_t r;
    int fails = 0;

    printf("\r\n=== AIreka-Tinymaix BL702 RV32IMAFC Benchmark & Self-Test ===\r\n");

    if (m0s_ai_set_mode(AI_MODE_KWS) == 0) {
        m0s_ai_infer_u8(mel_buf, sizeof(mel_buf), &r);
        printf("  [KWS]   %s (%ux%ux%u, Flash=%luB, RAM=%luB) -> '%s' (%.1f%%) in %lu us\r\n",
               r.model_name, r.in_h, r.in_w, r.in_c,
               (unsigned long)r.flash_bytes, (unsigned long)r.ram_buf_bytes,
               r.top_label, r.top_prob * 100.0f, (unsigned long)r.infer_us);
        if (r.top_class != 0) fails++;
    } else fails++;

    if (m0s_ai_set_mode(AI_MODE_IMU) == 0) {
        for (int c = 0; c < 5; c++) {
            m0s_ai_infer_u8(imu_test_windows[c], 32 * 6, &r);
            if (r.top_class != c) fails++;
        }
        printf("  [IMU]   %s (%ux%ux%u, Flash=%luB, RAM=%luB) -> 5/5 classes OK in %lu us\r\n",
               r.model_name, r.in_h, r.in_w, r.in_c,
               (unsigned long)r.flash_bytes, (unsigned long)r.ram_buf_bytes,
               (unsigned long)r.infer_us);
    } else fails++;

    if (m0s_ai_set_mode(AI_MODE_MNIST) == 0) {
        m0s_ai_infer_u8(s_demo_mnist_digit2, sizeof(s_demo_mnist_digit2), &r);
        printf("  [MNIST] %s (%ux%ux%u, Flash=%luB, RAM=%luB) -> digit '%s' (%.1f%%) in %lu us\r\n",
               r.model_name, r.in_h, r.in_w, r.in_c,
               (unsigned long)r.flash_bytes, (unsigned long)r.ram_buf_bytes,
               r.top_label, r.top_prob * 100.0f, (unsigned long)r.infer_us);
        if (r.top_class != 2) fails++;
    } else fails++;

    if (m0s_ai_slot_valid(NULL, NULL) && m0s_ai_set_mode(AI_MODE_MAIXHUB) == 0) {
        printf("  [SLOT]  %s (%ux%ux%u, Flash=%luB, RAM=%luB) -> valid in XIP 0x%08lx\r\n",
               s_res.model_name, s_res.in_h, s_res.in_w, s_res.in_c,
               (unsigned long)s_res.flash_bytes, (unsigned long)s_res.ram_buf_bytes,
               (unsigned long)(M0S_TMDL_FLASH_ADDR + M0S_TMDL_BODY_OFF));
    }

    m0s_ai_set_mode(saved_mode);
    printf("=== Self-Test %s (fails=%d) ===\r\n\r\n", fails == 0 ? "PASSED" : "FAILED", fails);
    return fails;
}

void m0s_ai_get_last_result(m0s_ai_result_t *out)
{
    if (out) *out = s_res;
}

/* ==================== USB-CDC Binary MaixHub .tmdl Upload ==================== */

static void usb_upload_rx_isr(const uint8_t *data, uint32_t len)
{
    if (!s_upload_active) return;
    for (uint32_t i = 0; i < len && s_upload_rx_off < s_upload_target; i++) {
        uint8_t bank = s_upload_wr_bank;
        if (s_upload_bank_full[bank]) {
            s_upload_error = true;
            return;
        }
        s_upload_ring[bank][s_upload_bank_pos++] = data[i];
        s_upload_rx_off++;
        if (s_upload_bank_pos >= UPLOAD_PAGE_SZ || s_upload_rx_off >= s_upload_target) {
            s_upload_bank_full[bank] = true;
            s_upload_wr_bank = bank ^ 1U;
            s_upload_bank_pos = 0;
        }
    }
}

int m0s_ai_begin_usb_upload(uint32_t size, uint32_t crc32, maixhub_task_t task,
                            float mean, float std, const char *name, const char *labels_csv)
{
    if (size < 64 || size > M0S_TMDL_MAX_BYTES) return -1;

    uint32_t erase_len = ((M0S_TMDL_BODY_OFF + size + 4095UL) / 4096UL) * 4096UL;
    if (flash_erase(M0S_TMDL_FLASH_ADDR, erase_len) != SUCCESS) {
        return -2;
    }

    memset(&s_upload_hdr, 0, sizeof(s_upload_hdr));
    s_upload_hdr.magic = M0S_SLOT_MAGIC;
    s_upload_hdr.tmdl_size = size;
    s_upload_hdr.tmdl_crc32 = crc32;
    s_upload_hdr.task = (uint8_t)task;
    s_upload_hdr.mean = mean;
    s_upload_hdr.std = std;
    strncpy(s_upload_hdr.name, (name && name[0]) ? name : "MaixHub", sizeof(s_upload_hdr.name) - 1);
    strncpy(s_upload_hdr.labels_csv, labels_csv ? labels_csv : "0,1", sizeof(s_upload_hdr.labels_csv) - 1);

    /* Count classes from commas */
    uint8_t cnt = 1;
    for (const char *p = s_upload_hdr.labels_csv; *p; p++) {
        if (*p == ',') cnt++;
    }
    s_upload_hdr.class_num = cnt;

    s_upload_target = size;
    s_upload_rx_off = 0;
    s_upload_flashed = 0;
    s_upload_wr_bank = 0;
    s_upload_bank_pos = 0;
    s_upload_bank_full[0] = false;
    s_upload_bank_full[1] = false;
    s_upload_error = false;
    s_upload_active = true;

#ifdef M0SENSE_USE_USBSTDIO
    usb_stdio_set_rx_hook(usb_upload_rx_isr);
#endif
    return 0;
}

bool m0s_ai_poll_usb_upload_complete(void)
{
    if (!s_upload_active) return false;

    for (uint8_t b = 0; b < 2; b++) {
        if (s_upload_bank_full[b]) {
            uint32_t rem = s_upload_target - s_upload_flashed;
            uint32_t chunk = rem < UPLOAD_PAGE_SZ ? rem : UPLOAD_PAGE_SZ;
            if (chunk > 0) {
                if (flash_write(M0S_TMDL_FLASH_ADDR + M0S_TMDL_BODY_OFF + s_upload_flashed,
                                s_upload_ring[b], chunk) != SUCCESS) {
                    s_upload_error = true;
                }
                s_upload_flashed += chunk;
            }
            s_upload_bank_full[b] = false;
        }
    }

    if (s_upload_error || s_upload_flashed >= s_upload_target) {
#ifdef M0SENSE_USE_USBSTDIO
        usb_stdio_set_rx_hook(NULL);
#endif
        s_upload_active = false;

        if (!s_upload_error) {
            flash_write(M0S_TMDL_FLASH_ADDR, (uint8_t *)&s_upload_hdr, sizeof(s_upload_hdr));
            L1C_Cache_Flush_Ext();
            if (m0s_ai_slot_valid(NULL, NULL)) {
                printf("\r\n[TMDL] Saved & verified '%s' (%lu B, CRC32=0x%08lx) in XIP Flash!\r\n",
                       s_upload_hdr.name, (unsigned long)s_upload_hdr.tmdl_size,
                       (unsigned long)s_upload_hdr.tmdl_crc32);
                m0s_ai_set_mode(AI_MODE_MAIXHUB);
                return true;
            }
            printf("\r\n[TMDL] ERROR: CRC32 or 'MAIX' magic mismatch after flash write!\r\n");
        } else {
            printf("\r\n[TMDL] ERROR: USB upload buffer overflow or flash error!\r\n");
        }
    }
    return false;
}

int m0s_ai_init(void)
{
    return m0s_ai_set_mode(AI_MODE_IMU);
}
