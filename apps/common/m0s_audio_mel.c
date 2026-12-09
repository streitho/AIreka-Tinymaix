#include "m0s_audio_mel.h"
#include "m0s_pins.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include <bflb_platform.h>
#include <bl702_glb.h>
#include <bl702_pds.h>
#include <hal_adc.h>
#include <hal_dma.h>
#include <hal_gpio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define NFFT       (512)
#define NFFT_HALF  (NFFT / 2 + 1) /* 257 bins */

/* DMA ping-pong raw 32-bit FIFO words from ADC0 (512 samples per buffer = 2048 bytes) */
static uint32_t s_adc_dma_buf[2][M0S_AUDIO_FRAME_N] __attribute__((aligned(4)));
static volatile uint8_t s_dma_write_idx = 0;
static volatile uint8_t s_ready_idx = 0;
static volatile bool    s_frame_ready = false;

static int16_t  s_pcm_frame[M0S_AUDIO_FRAME_N];
static uint8_t  s_mel_ring[M0S_MEL_FRAMES][M0S_MEL_BINS];
static uint32_t s_mel_head = 0;
static m0s_audio_status_t s_st = {0};

/* Precomputed Mel filterbank bin boundaries (left, center, right) in 0..256 */
static uint16_t s_mel_bin[M0S_MEL_BINS + 2];
static float    s_fft_re[NFFT];
static float    s_fft_im[NFFT];
static float    s_pow_spec[NFFT_HALF];
static float    s_cos_tbl[NFFT / 2];
static float    s_sin_tbl[NFFT / 2];

static void init_fft_and_mel_tables(void)
{
    for (int i = 0; i < NFFT / 2; i++) {
        float ang = -2.0f * (float)M_PI * (float)i / (float)NFFT;
        s_cos_tbl[i] = cosf(ang);
        s_sin_tbl[i] = sinf(ang);
    }

    /* Matches TinyMaix examples/kws/audio/wav2array.py:
     * high_freq_mel = 2595 * log10(1 + (16000/2)/700), 40 filters across 257 FFT bins */
    const float high_mel = 2595.0f * log10f(1.0f + ((float)(M0S_AUDIO_SR / 2) / 700.0f));
    for (int i = 0; i < M0S_MEL_BINS + 2; i++) {
        float mel = (high_mel * (float)i) / (float)(M0S_MEL_BINS + 1);
        float hz = 700.0f * (powf(10.0f, mel / 2595.0f) - 1.0f);
        float b = (hz / (float)(M0S_AUDIO_SR / 2)) * (float)(NFFT / 2);
        if (b < 0.0f) b = 0.0f;
        if (b > (float)(NFFT / 2)) b = (float)(NFFT / 2);
        s_mel_bin[i] = (uint16_t)(b + 0.5f);
    }
}

static void fft512_inplace(float re[NFFT], float im[NFFT])
{
    /* Bit-reversal permutation */
    int j = 0;
    for (int i = 0; i < NFFT; i++) {
        if (i < j) {
            float tr = re[i]; re[i] = re[j]; re[j] = tr;
            float ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
        int m = NFFT >> 1;
        while (m >= 1 && j >= m) {
            j -= m;
            m >>= 1;
        }
        j += m;
    }

    /* Cooley-Tukey radix-2 butterflies */
    for (int len = 2; len <= NFFT; len <<= 1) {
        int half = len >> 1;
        int step = NFFT / len;
        for (int i = 0; i < NFFT; i += len) {
            int tw = 0;
            for (int k = 0; k < half; k++) {
                float wr = s_cos_tbl[tw];
                float wi = s_sin_tbl[tw];
                tw += step;
                int u = i + k;
                int v = u + half;
                float tr = wr * re[v] - wi * im[v];
                float ti = wr * im[v] + wi * re[v];
                re[v] = re[u] - tr;
                im[v] = im[u] - ti;
                re[u] += tr;
                im[u] += ti;
            }
        }
    }
}

static void compute_mel_row(const int16_t pcm[M0S_AUDIO_FRAME_N], uint8_t out_row[M0S_MEL_BINS])
{
    /* Pre-emphasis 0.97 (matching wav2array.py) */
    s_fft_re[0] = (float)pcm[0];
    s_fft_im[0] = 0.0f;
    for (int i = 1; i < M0S_AUDIO_FRAME_N; i++) {
        s_fft_re[i] = (float)pcm[i] - 0.97f * (float)pcm[i - 1];
        s_fft_im[i] = 0.0f;
    }

    fft512_inplace(s_fft_re, s_fft_im);

    for (int k = 0; k < NFFT_HALF; k++) {
        s_pow_spec[k] = s_fft_re[k] * s_fft_re[k] + s_fft_im[k] * s_fft_im[k];
    }

    for (int m = 0; m < M0S_MEL_BINS; m++) {
        int left   = s_mel_bin[m];
        int center = s_mel_bin[m + 1];
        int right  = s_mel_bin[m + 2];
        if (center <= left) center = left + 1;
        if (right <= center) right = center + 1;

        float energy = 1e-7f;
        float inv_l = 1.0f / (float)(center - left);
        for (int k = left; k < center && (k + 1) < NFFT_HALF; k++) {
            float w = (float)(k + 1 - left) * inv_l;
            energy += s_pow_spec[k + 1] * w;
        }
        float inv_r = 1.0f / (float)(right - center);
        for (int k = center; k < right && (k + 1) < NFFT_HALF; k++) {
            float w = (float)(right - (k + 1)) * inv_r;
            energy += s_pow_spec[k + 1] * w;
        }

        /* Exact TinyMaix KWS scaling: (ln(energy) - 3.0) * 10.0 -> uint8 */
        float v = (logf(energy) - 3.0f) * 10.0f;
        if (v < 0.0f) v = 0.0f;
        if (v > 255.0f) v = 255.0f;
        out_row[m] = (uint8_t)(v + 0.5f);
    }
}

static void adc_dma_irq_cb(struct device *dev, void *args, uint32_t size, uint32_t state)
{
    (void)dev;
    (void)args;
    (void)size;
    (void)state;
    uint8_t done_idx = s_dma_write_idx;
    uint8_t next_idx = done_idx ^ 1U;
    s_dma_write_idx = next_idx;

    struct device *adc_dev = device_find("mic_adc");
    if (adc_dev) {
        device_read(adc_dev, 0, s_adc_dma_buf[next_idx], sizeof(s_adc_dma_buf[0]));
    }
    s_ready_idx = done_idx;
    s_frame_ready = true;
}

int m0s_audio_init(void)
{
    if (s_st.initialized) return 0;

    init_fft_and_mel_tables();
    memset(s_mel_ring, 0, sizeof(s_mel_ring));

    /* Configure BL702 24.576 MHz Audio PLL -> 1.024 MHz ADC root -> /4 -> /16 avg = 16,000 Hz */
    uint32_t tmpVal = BL_RD_REG(GLB_BASE, GLB_CGEN_CFG1);
    tmpVal &= (~(1U << BL_AHB_SLAVE1_GPIP));
    BL_WR_REG(GLB_BASE, GLB_CGEN_CFG1, tmpVal);

    PDS_Set_Audio_PLL_Freq(AUDIO_PLL_24576000_HZ);
    GLB_Set_ADC_CLK(ENABLE, GLB_ADC_CLK_AUDIO_PLL, 23);

    tmpVal |= (1U << BL_AHB_SLAVE1_GPIP);
    BL_WR_REG(GLB_BASE, GLB_CGEN_CFG1, tmpVal);

    GLB_GPIO_Type mic_pin = M0S_MIC_IN_PIN;
    GLB_GPIO_Func_Init(GPIO_FUN_ANALOG, &mic_pin, 1);

    adc_register(ADC0_INDEX, "mic_adc");
    struct device *mic_adc = device_find("mic_adc");
    if (!mic_adc) return -1;

    ADC_DEV(mic_adc)->clk_div = ADC_CLOCK_DIV_4;
    ADC_DEV(mic_adc)->data_width = ADC_DATA_WIDTH_14B_WITH_16_AVERAGE;
    ADC_DEV(mic_adc)->continuous_conv_mode = ENABLE;
    ADC_DEV(mic_adc)->vref = ADC_VREF_2V;
    ADC_DEV(mic_adc)->fifo_threshold = ADC_FIFO_THRESHOLD_16BYTE;
    ADC_DEV(mic_adc)->gain = ADC_GAIN_2;
    device_open(mic_adc, DEVICE_OFLAG_DMA_RX);

    dma_register(DMA0_CH0_INDEX, "mic_dma");
    struct device *dma_ch0 = device_find("mic_dma");
    if (!dma_ch0) return -2;

    DMA_DEV(dma_ch0)->direction = DMA_PERIPH_TO_MEMORY;
    DMA_DEV(dma_ch0)->transfer_mode = DMA_LLI_ONCE_MODE;
    DMA_DEV(dma_ch0)->src_req = DMA_REQUEST_ADC0;
    DMA_DEV(dma_ch0)->dst_req = DMA_REQUEST_NONE;
    DMA_DEV(dma_ch0)->src_addr_inc = DMA_ADDR_INCREMENT_DISABLE;
    DMA_DEV(dma_ch0)->dst_addr_inc = DMA_ADDR_INCREMENT_ENABLE;
    DMA_DEV(dma_ch0)->src_burst_size = DMA_BURST_INCR1;
    DMA_DEV(dma_ch0)->dst_burst_size = DMA_BURST_INCR1;
    DMA_DEV(dma_ch0)->src_width = DMA_TRANSFER_WIDTH_32BIT;
    DMA_DEV(dma_ch0)->dst_width = DMA_TRANSFER_WIDTH_32BIT;
    device_open(dma_ch0, 0);
    device_set_callback(dma_ch0, adc_dma_irq_cb);
    device_control(dma_ch0, DEVICE_CTRL_SET_INT, NULL);
    device_control(mic_adc, DEVICE_CTRL_ATTACH_RX_DMA, dma_ch0);

    adc_channel_t posChList[] = { ADC_CHANNEL2 };
    adc_channel_t negChList[] = { ADC_CHANNEL_GND };
    adc_channel_cfg_t ch_cfg = {
        .pos_channel = posChList,
        .neg_channel = negChList,
        .num = 1,
    };
    if (adc_channel_config(mic_adc, &ch_cfg) != SUCCESS) {
        return -3;
    }

    s_dma_write_idx = 0;
    s_frame_ready = false;
    adc_channel_start(mic_adc);
    device_read(mic_adc, 0, s_adc_dma_buf[0], sizeof(s_adc_dma_buf[0]));

    s_st.initialized = true;
    return 0;
}

bool m0s_audio_process_pending(void)
{
    if (!s_frame_ready) return false;
    uint8_t idx = s_ready_idx;
    s_frame_ready = false;

    const uint32_t *raw = s_adc_dma_buf[idx];
    uint32_t mean_acc = 0;
    for (int i = 0; i < M0S_AUDIO_FRAME_N; i++) {
        uint16_t v = (uint16_t)((raw[i] & 0xFFFFU) >> 2);
        s_pcm_frame[i] = (int16_t)v;
        mean_acc += v;
    }
    int32_t dc = (int32_t)(mean_acc / M0S_AUDIO_FRAME_N);

    float sq_sum = 0.0f;
    int16_t peak = 0;
    for (int i = 0; i < M0S_AUDIO_FRAME_N; i++) {
        int32_t centered = ((int32_t)s_pcm_frame[i] - dc) << 5;
        if (centered > 32767) centered = 32767;
        if (centered < -32768) centered = -32768;
        int16_t s = (int16_t)centered;
        s_pcm_frame[i] = s;
        int16_t a = s < 0 ? (int16_t)(-s) : s;
        if (a > peak) peak = a;
        float fn = (float)s / 32768.0f;
        sq_sum += fn * fn;
    }

    uint32_t slot = s_mel_head % M0S_MEL_FRAMES;
    compute_mel_row(s_pcm_frame, s_mel_ring[slot]);
    memcpy(s_st.last_mel_row, s_mel_ring[slot], M0S_MEL_BINS);
    s_mel_head++;

    s_st.frames_captured++;
    s_st.peak_pcm = peak;
    s_st.rms_norm = sqrtf(sq_sum / (float)M0S_AUDIO_FRAME_N);
    return true;
}

void m0s_audio_get_mel_window(uint8_t out_mel[M0S_MEL_FRAMES * M0S_MEL_BINS])
{
    uint32_t start = s_mel_head;
    for (uint32_t t = 0; t < M0S_MEL_FRAMES; t++) {
        uint32_t slot = (start + t) % M0S_MEL_FRAMES;
        memcpy(&out_mel[t * M0S_MEL_BINS], s_mel_ring[slot], M0S_MEL_BINS);
    }
}

void m0s_audio_get_status(m0s_audio_status_t *out)
{
    if (out) *out = s_st;
}
