#include "m0s_imu.h"
#include "m0s_pins.h"

#include <math.h>
#include <string.h>

#include <bflb_platform.h>
#include <bl702_glb.h>
#include <hal_gpio.h>
#include <hal_i2c.h>

#define QMI8658_ADDR_A      (0x6A)
#define QMI8658_ADDR_B      (0x6B)
#define QMI8658_REG_WHOAMI  (0x00)
#define QMI8658_REG_CTRL1   (0x02)
#define QMI8658_REG_AX_L    (0x35)

#define MSA301_ADDR         (0x26)
#define MSA301_REG_WHOAMI   (0x01)
#define MSA301_REG_AX_L     (0x02)
#define MSA301_REG_RES_RNG  (0x0F)
#define MSA301_REG_PWR_MODE (0x11)

static struct device   *s_i2c = NULL;
static m0s_imu_sample_t s_latest = {0};
static uint8_t          s_win_ring[M0S_IMU_WINDOW_LEN][M0S_IMU_AXES];
static uint32_t         s_win_head = 0;

static int i2c_reg_read(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (!s_i2c) return -1;
    i2c_msg_t msg = {
        .slaveaddr = addr,
        .subaddr = reg,
        .buf = buf,
        .len = len,
        .flags = SUB_ADDR_1BYTE | I2C_RD,
    };
    return i2c_transfer(s_i2c, &msg, 1);
}

static int i2c_reg_write(uint8_t addr, uint8_t reg, const uint8_t *buf, uint16_t len)
{
    if (!s_i2c) return -1;
    uint8_t tmp[16];
    if (len > sizeof(tmp)) return -1;
    memcpy(tmp, buf, len);
    i2c_msg_t msg = {
        .slaveaddr = addr,
        .subaddr = reg,
        .buf = tmp,
        .len = len,
        .flags = SUB_ADDR_1BYTE | I2C_WR,
    };
    return i2c_transfer(s_i2c, &msg, 1);
}

static uint8_t clamp_norm_u8(float norm_m1_p1)
{
    if (norm_m1_p1 < -1.0f) norm_m1_p1 = -1.0f;
    if (norm_m1_p1 >  1.0f) norm_m1_p1 =  1.0f;
    int v = (int)(norm_m1_p1 * 127.0f + 128.5f);
    if (v < 0) v = 0;
    if (v > 255) v = 255;
    return (uint8_t)v;
}

const char *m0s_imu_chip_name(m0s_imu_chip_t chip)
{
    switch (chip) {
    case M0S_IMU_QMI8658A: return "QMI8658A (6-Axis)";
    case M0S_IMU_MSA301:   return "MSA301 (3-Axis)";
    default:               return "None";
    }
}

int m0s_imu_init(void)
{
    memset(s_win_ring, 128, sizeof(s_win_ring));

    GLB_GPIO_Type gpios[2] = { M0S_IMU_SCL_PIN, M0S_IMU_SDA_PIN };
    GLB_GPIO_Func_Init(GPIO_FUN_I2C, gpios, 2);

    i2c_register(I2C0_INDEX, "imu_i2c");
    s_i2c = device_find("imu_i2c");
    if (!s_i2c) return -1;
    device_open(s_i2c, DEVICE_OFLAG_DEFAULT);

    /* 1. Probe QMI8658A at 0x6A / 0x6B (official Sipeed M0sense 6-axis IMU) */
    const uint8_t qmi_addrs[2] = { QMI8658_ADDR_A, QMI8658_ADDR_B };
    for (int i = 0; i < 2; i++) {
        uint8_t who = 0;
        if (i2c_reg_read(qmi_addrs[i], QMI8658_REG_WHOAMI, &who, 1) == 0 && (who == 0x05 || who != 0xFF)) {
            /* CTRL1=0x60 (addr auto-inc), CTRL2=0x15 (+/-4g, 250Hz), CTRL3=0x55 (+/-512dps, 250Hz), CTRL7=0x03 (acc+gyro EN) */
            const uint8_t cfg[7] = { 0x60, 0x15, 0x55, 0x00, 0x00, 0x00, 0x03 };
            if (i2c_reg_write(qmi_addrs[i], QMI8658_REG_CTRL1, cfg, sizeof(cfg)) == 0) {
                s_latest.present = true;
                s_latest.chip = M0S_IMU_QMI8658A;
                s_latest.i2c_addr = qmi_addrs[i];
                return 0;
            }
        }
    }

    /* 2. Fallback probe: MSA301 3-axis accelerometer at 0x26 */
    uint8_t msa_id = 0;
    if (i2c_reg_read(MSA301_ADDR, MSA301_REG_WHOAMI, &msa_id, 1) == 0 && msa_id == 0x13) {
        uint8_t pwr = 0x00; /* Normal mode */
        uint8_t rng = 0x01; /* +/- 4g, 14-bit */
        i2c_reg_write(MSA301_ADDR, MSA301_REG_PWR_MODE, &pwr, 1);
        i2c_reg_write(MSA301_ADDR, MSA301_REG_RES_RNG, &rng, 1);
        s_latest.present = true;
        s_latest.chip = M0S_IMU_MSA301;
        s_latest.i2c_addr = MSA301_ADDR;
        return 0;
    }

    s_latest.present = false;
    s_latest.chip = M0S_IMU_NONE;
    return -2;
}

bool m0s_imu_poll(m0s_imu_sample_t *out)
{
    if (!s_latest.present) {
        if (out) *out = s_latest;
        return false;
    }

    float ax = 0, ay = 0, az = 1.0f, gx = 0, gy = 0, gz = 0;

    if (s_latest.chip == M0S_IMU_QMI8658A) {
        uint8_t raw[12];
        if (i2c_reg_read(s_latest.i2c_addr, QMI8658_REG_AX_L, raw, 12) != 0) {
            return false;
        }
        int16_t rax = (int16_t)((raw[1] << 8) | raw[0]);
        int16_t ray = (int16_t)((raw[3] << 8) | raw[2]);
        int16_t raz = (int16_t)((raw[5] << 8) | raw[4]);
        int16_t rgx = (int16_t)((raw[7] << 8) | raw[6]);
        int16_t rgy = (int16_t)((raw[9] << 8) | raw[8]);
        int16_t rgz = (int16_t)((raw[11] << 8) | raw[10]);

        /* +/- 4g -> 8192 LSB/g; +/- 512 dps -> 64 LSB/dps */
        ax = (float)rax / 8192.0f;
        ay = (float)ray / 8192.0f;
        az = (float)raz / 8192.0f;
        gx = (float)rgx / 64.0f;
        gy = (float)rgy / 64.0f;
        gz = (float)rgz / 64.0f;
    } else if (s_latest.chip == M0S_IMU_MSA301) {
        uint8_t raw[6];
        if (i2c_reg_read(s_latest.i2c_addr, MSA301_REG_AX_L, raw, 6) != 0) {
            return false;
        }
        int16_t rax = (int16_t)((raw[1] << 8) | raw[0]) >> 2;
        int16_t ray = (int16_t)((raw[3] << 8) | raw[2]) >> 2;
        int16_t raz = (int16_t)((raw[5] << 8) | raw[4]) >> 2;
        ax = (float)rax / 2048.0f;
        ay = (float)ray / 2048.0f;
        az = (float)raz / 2048.0f;
    }

    s_latest.ax_g = ax;
    s_latest.ay_g = ay;
    s_latest.az_g = az;
    s_latest.gx_dps = gx;
    s_latest.gy_dps = gy;
    s_latest.gz_dps = gz;
    s_latest.acc_mag_g = sqrtf(ax * ax + ay * ay + az * az);
    s_latest.pitch_deg = atan2f(-ax, sqrtf(ay * ay + az * az) + 1e-5f) * 57.29578f;
    s_latest.roll_deg  = atan2f(ay, az + 1e-5f) * 57.29578f;
    s_latest.samples_read++;

    /* Normalize into 32x6 uint8 gesture window: [-2g..+2g] and [-500..+500 dps] -> [0..255] */
    uint32_t slot = s_win_head % M0S_IMU_WINDOW_LEN;
    s_win_ring[slot][0] = clamp_norm_u8(ax / 2.0f);
    s_win_ring[slot][1] = clamp_norm_u8(ay / 2.0f);
    s_win_ring[slot][2] = clamp_norm_u8(az / 2.0f);
    s_win_ring[slot][3] = clamp_norm_u8(gx / 500.0f);
    s_win_ring[slot][4] = clamp_norm_u8(gy / 500.0f);
    s_win_ring[slot][5] = clamp_norm_u8(gz / 500.0f);
    s_win_head++;

    if (out) *out = s_latest;
    return true;
}

void m0s_imu_get_window_u8(uint8_t out_win[M0S_IMU_WINDOW_LEN * M0S_IMU_AXES])
{
    uint32_t start = s_win_head;
    for (uint32_t t = 0; t < M0S_IMU_WINDOW_LEN; t++) {
        uint32_t slot = (start + t) % M0S_IMU_WINDOW_LEN;
        memcpy(&out_win[t * M0S_IMU_AXES], s_win_ring[slot], M0S_IMU_AXES);
    }
}

void m0s_imu_get_latest(m0s_imu_sample_t *out)
{
    if (out) *out = s_latest;
}
