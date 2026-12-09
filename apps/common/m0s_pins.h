#pragma once

/* Sipeed M0sense (Bouffalo Lab BL702) Onboard Pin Mapping */
#define M0S_IMU_INT_PIN     (0)
#define M0S_LCD_CS_PIN      (1)
#define M0S_BTN_PIN         (2)
#define M0S_MIC_IN_PIN      (17)  /* ADC0_CH2 */

/* Shared RGB LED (active-low) & 8-pin FPC 0.96" 160x80 ST7735S SPI LCD pins */
#define M0S_LED_B_PIN       (23)
#define M0S_LED_G_PIN       (24)
#define M0S_LED_R_PIN       (25)

#define M0S_LCD_SCK_PIN     (M0S_LED_B_PIN)
#define M0S_LCD_SDA_PIN     (M0S_LED_G_PIN)
#define M0S_LCD_DC_PIN      (M0S_LED_R_PIN)

/* Onboard I2C0 Bus (QMI8658A / MSA301 IMU) */
#define M0S_IMU_SCL_PIN     (26)
#define M0S_IMU_SDA_PIN     (27)

/* Top 64 KB of 512 KB BL702 internal flash reserved for persistent MaixHub .tmdl user model */
#define M0S_TMDL_FLASH_ADDR (0x00070000UL)
#define M0S_TMDL_FLASH_MAX  (64UL * 1024UL)
#define M0S_TMDL_HDR_SIZE   (256UL)
#define M0S_TMDL_BODY_OFF   (0x00000100UL)
#define M0S_TMDL_MAX_BYTES  (M0S_TMDL_FLASH_MAX - M0S_TMDL_HDR_SIZE)
