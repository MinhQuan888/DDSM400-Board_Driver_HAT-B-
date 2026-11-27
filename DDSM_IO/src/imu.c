#include "imu.h"

#include <math.h>
#include <string.h>

#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define CH_CONTROL        2
#define CH_REPORTS        3
#define SH2_SET_FEATURE   0xFD
#define RPT_GYRO_CAL      0x02   /* 10 bytes, Q9 rad/s */
#define RPT_GAME_RV       0x08   /* 12 bytes, Q14 quaternion */
#define RPT_TS_REBASE     0xFA   /* 5 bytes */
#define RPT_TS_BASE       0xFB   /* 5 bytes */
#define REPORT_PERIOD_US  10000  /* 100 Hz */
#define RAD2DEG           57.29578f

static int           s_port;
static uint8_t       s_addr;
static uint8_t       s_seq[6];
static uint8_t       s_buf[512];
static bno085_data_t s_data;
static float         s_yaw_raw;
static float         s_yaw_offset;

static float wrap180(float a)
{
    while (a > 180.0f)  a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

/* One SHTP packet. *len = 0 when the sensor has nothing to send.
 * The first 4-byte read only gets the length; the second read returns the
 * whole packet again starting with its header. */
static bool rx_packet(uint16_t *len, uint8_t *channel)
{
    uint8_t hdr[4];

    if (i2c_master_read_from_device(s_port, s_addr, hdr, sizeof(hdr),
                                    pdMS_TO_TICKS(20)) != ESP_OK) {
        return false;
    }
    uint16_t n = (uint16_t)(hdr[0] | (hdr[1] << 8)) & 0x7FFF;
    if (n <= 4 || n == 0x7FFF) {
        *len = 0;
        return true;
    }
    if (n > sizeof(s_buf)) {
        n = sizeof(s_buf);          /* rest arrives as a continuation, ignored */
    }
    if (i2c_master_read_from_device(s_port, s_addr, s_buf, n,
                                    pdMS_TO_TICKS(50)) != ESP_OK) {
        return false;
    }
    *len = n;
    *channel = s_buf[2];
    return true;
}

static void parse_reports(const uint8_t *p, int n)
{
    int i = 0;

    while (i < n) {
        uint8_t id = p[i];

        if (id == RPT_TS_BASE || id == RPT_TS_REBASE) {
            i += 5;
        } else if (id == RPT_GAME_RV && i + 12 <= n) {
            int16_t qi = (int16_t)(p[i + 4]  | (p[i + 5]  << 8));
            int16_t qj = (int16_t)(p[i + 6]  | (p[i + 7]  << 8));
            int16_t qk = (int16_t)(p[i + 8]  | (p[i + 9]  << 8));
            int16_t qr = (int16_t)(p[i + 10] | (p[i + 11] << 8));
            float x = qi / 16384.0f, y = qj / 16384.0f;
            float z = qk / 16384.0f, w = qr / 16384.0f;

            float s = 2.0f * (w * y - z * x);
            if (s > 1.0f)  s = 1.0f;
            if (s < -1.0f) s = -1.0f;

            s_yaw_raw = atan2f(2.0f * (w * z + x * y),
                               1.0f - 2.0f * (y * y + z * z)) * RAD2DEG;
            s_data.yaw_deg   = wrap180(s_yaw_raw - s_yaw_offset);
            s_data.pitch_deg = asinf(s) * RAD2DEG;
            s_data.roll_deg  = atan2f(2.0f * (w * x + y * z),
                                      1.0f - 2.0f * (x * x + y * y)) * RAD2DEG;
            s_data.accuracy  = p[i + 2] & 0x03;
            s_data.valid     = true;
            s_data.count++;
            i += 12;
        } else if (id == RPT_GYRO_CAL && i + 10 <= n) {
            int16_t gz = (int16_t)(p[i + 8] | (p[i + 9] << 8));
            s_data.gyro_z_dps = (gz / 512.0f) * RAD2DEG;
            i += 10;
        } else {
            break;                  /* unknown report: skip rest of packet */
        }
    }
}

static bool set_feature(uint8_t report_id, uint32_t period_us)
{
    uint8_t pkt[21] = {0};

    pkt[0] = sizeof(pkt);
    pkt[2] = CH_CONTROL;
    pkt[3] = s_seq[CH_CONTROL]++;
    pkt[4] = SH2_SET_FEATURE;
    pkt[5] = report_id;
    pkt[9]  = (uint8_t)(period_us);
    pkt[10] = (uint8_t)(period_us >> 8);
    pkt[11] = (uint8_t)(period_us >> 16);
    pkt[12] = (uint8_t)(period_us >> 24);

    return i2c_master_write_to_device(s_port, s_addr, pkt, sizeof(pkt),
                                      pdMS_TO_TICKS(50)) == ESP_OK;
}

bool bno085_init(int i2c_port, uint8_t addr)
{
    s_port = i2c_port;
    s_addr = addr;
    memset(&s_data, 0, sizeof(s_data));
    memset(s_seq, 0, sizeof(s_seq));
    s_yaw_offset = 0.0f;

    /* Drain the power-up advertisement / reset-complete packets. */
    vTaskDelay(pdMS_TO_TICKS(300));
    uint16_t len;
    uint8_t ch;
    bool seen = false;
    for (int i = 0; i < 40; i++) {
        if (!rx_packet(&len, &ch)) {
            break;
        }
        seen = true;
        if (len == 0) {
            break;
        }
    }
    if (!seen) {
        return false;                       /* no ACK at this address */
    }

    return set_feature(RPT_GAME_RV, REPORT_PERIOD_US) &&
           set_feature(RPT_GYRO_CAL, REPORT_PERIOD_US);
}

void bno085_poll(void)
{
    uint16_t len;
    uint8_t ch;

    for (int i = 0; i < 30; i++) {          /* drain queued packets */
        if (!rx_packet(&len, &ch) || len == 0) {
            return;
        }
        if (ch == CH_REPORTS) {
            parse_reports(s_buf + 4, len - 4);
        }
    }
}

const bno085_data_t *bno085_get(void)
{
    return &s_data;
}

void bno085_zero_yaw(void)
{
    s_yaw_offset = s_yaw_raw;
    s_data.yaw_deg = 0.0f;
}
