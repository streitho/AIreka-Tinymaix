#include "m0s_display.h"
#include "m0s_pins.h"

#include <stdio.h>
#include <string.h>

#include <bflb_platform.h>
#include <bl702_glb.h>
#include <hal_gpio.h>
#include "mcu_lcd.h"

/* RGB565 Colors */
#define COL_BG      (0x0842) /* Deep navy */
#define COL_HDR_BG  (0x1147)
#define COL_WHITE   (0xFFFF)
#define COL_CYAN    (0x07FF)
#define COL_GREEN   (0x07E0)
#define COL_YELLOW  (0xFFE0)
#define COL_ORANGE  (0xFD20)
#define COL_RED     (0xF800)
#define COL_GRAY    (0x4208)

static bool s_lcd_mode = true;
static bool s_lcd_inited = false;
static m0s_ai_mode_t s_last_mode = (m0s_ai_mode_t)0xFF;

static void init_rgb_led_pins(void)
{
    GLB_GPIO_Type pins[3] = { M0S_LED_R_PIN, M0S_LED_G_PIN, M0S_LED_B_PIN };
    GLB_GPIO_Func_Init(GPIO_FUN_GPIO, pins, 3);
    gpio_set_mode(M0S_LED_R_PIN, GPIO_OUTPUT_PP_MODE);
    gpio_set_mode(M0S_LED_G_PIN, GPIO_OUTPUT_PP_MODE);
    gpio_set_mode(M0S_LED_B_PIN, GPIO_OUTPUT_PP_MODE);
    /* Active-low RGB LED on M0sense: 1 = OFF, 0 = ON */
    gpio_write(M0S_LED_R_PIN, 1);
    gpio_write(M0S_LED_G_PIN, 1);
    gpio_write(M0S_LED_B_PIN, 1);
}

static void set_rgb_led(bool r, bool g, bool b)
{
    gpio_write(M0S_LED_R_PIN, r ? 0 : 1);
    gpio_write(M0S_LED_G_PIN, g ? 0 : 1);
    gpio_write(M0S_LED_B_PIN, b ? 0 : 1);
}

static void init_lcd_panel(void)
{
    GLB_GPIO_Type spi_pins[2] = { M0S_LCD_SCK_PIN, M0S_LCD_SDA_PIN };
    GLB_GPIO_Func_Init(GPIO_FUN_SPI, spi_pins, 2);
    if (lcd_init() == 0) {
        lcd_set_dir(3, 0); /* 160x80 landscape */
        lcd_clear(COL_BG);
        s_lcd_inited = true;
        s_last_mode = (m0s_ai_mode_t)0xFF;
    } else {
        s_lcd_inited = false;
    }
}

void m0s_display_init(bool enable_lcd)
{
    s_lcd_mode = enable_lcd;
    if (enable_lcd) {
        init_lcd_panel();
    } else {
        init_rgb_led_pins();
    }
}

void m0s_display_set_lcd_enabled(bool enable_lcd)
{
    if (s_lcd_mode == enable_lcd) return;
    s_lcd_mode = enable_lcd;
    if (enable_lcd) {
        init_lcd_panel();
    } else {
        s_lcd_inited = false;
        init_rgb_led_pins();
    }
}

bool m0s_display_is_lcd_enabled(void)
{
    return s_lcd_mode;
}

static void draw_padded_line(uint16_t x, uint16_t y, uint16_t fg, uint16_t bg, const char *text, int width_chars)
{
    char line[24];
    int n = (int)strlen(text);
    if (width_chars > 20) width_chars = 20;
    for (int i = 0; i < width_chars; i++) {
        line[i] = (i < n) ? text[i] : ' ';
    }
    line[width_chars] = '\0';
    lcd_draw_str_ascii16(x, y, fg, bg, (uint8_t *)line, (uint8_t)width_chars);
}

void m0s_display_render(const m0s_ai_result_t *ai,
                        const m0s_imu_sample_t *imu,
                        const m0s_audio_status_t *aud)
{
    if (!ai) return;

    if (!s_lcd_mode || !s_lcd_inited) {
        /* Color-code RGB LED by AI prediction class */
        int c = ai->top_class;
        if (!ai->loaded)       set_rgb_led(true, false, false);
        else if (c <= 0)       set_rgb_led(false, true, false);  /* Green: Idle / Wakeword 0 */
        else if (c == 1)       set_rgb_led(false, false, true);  /* Blue: Wave / Wakeword 1 */
        else if (c == 2)       set_rgb_led(false, true, true);   /* Cyan: Tilt / Background */
        else if (c == 3)       set_rgb_led(true, false, true);   /* Magenta: Rotate */
        else                   set_rgb_led(true, true, false);   /* Yellow: Tap / Other */
        return;
    }

    if (ai->mode != s_last_mode) {
        lcd_clear(COL_BG);
        s_last_mode = ai->mode;
    }

    char buf[24];
    /* Row 0 (y=0..15): Header with mode & latency */
    snprintf(buf, sizeof(buf), "AIreka %-8s %2lums",
             m0s_ai_mode_name(ai->mode),
             (unsigned long)((ai->infer_us + 500) / 1000));
    draw_padded_line(0, 0, COL_CYAN, COL_HDR_BG, buf, 20);

    /* Row 1 (y=18..33): Predicted class + probability */
    uint16_t cls_col = (ai->top_prob >= 0.75f) ? COL_GREEN : (ai->top_prob >= 0.45f ? COL_YELLOW : COL_WHITE);
    snprintf(buf, sizeof(buf), "%-13s %4.0f%%",
             ai->top_label ? ai->top_label : "-",
             (double)(ai->top_prob * 100.0f));
    draw_padded_line(0, 18, cls_col, COL_BG, buf, 20);

    /* Row 2 (y=38..45): Confidence progress bar (152 px wide) */
    int bar_w = (int)(ai->top_prob * 152.0f + 0.5f);
    if (bar_w < 0) bar_w = 0;
    if (bar_w > 152) bar_w = 152;
    if (bar_w > 0) {
        lcd_draw_area(4, 38, (uint16_t)(4 + bar_w), 45, cls_col);
    }
    if (bar_w < 152) {
        lcd_draw_area((uint16_t)(4 + bar_w), 38, 156, 45, COL_GRAY);
    }

    /* Row 3 (y=50..65): Live Sensor Telemetry Footer */
    if (ai->mode == AI_MODE_KWS && aud) {
        snprintf(buf, sizeof(buf), "Mic PK:%5d F:%4lu",
                 (int)aud->peak_pcm, (unsigned long)(aud->frames_captured % 10000));
    } else if (imu && imu->present) {
        snprintf(buf, sizeof(buf), "A:%+.1f %+.1f %+.1fg",
                 (double)imu->ax_g, (double)imu->ay_g, (double)imu->az_g);
    } else {
        snprintf(buf, sizeof(buf), "RAM:%luB FL:%luK",
                 (unsigned long)ai->ram_buf_bytes, (unsigned long)((ai->flash_bytes + 1023) / 1024));
    }
    draw_padded_line(0, 52, COL_ORANGE, COL_BG, buf, 20);
}
