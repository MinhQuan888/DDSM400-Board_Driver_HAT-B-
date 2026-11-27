/*
 * DDSM400 driver test console (ESP-IDF, PlatformIO).
 *
 * Type commands in the serial monitor (115200) to call each API of DDSM400.c
 * one by one. Every bus transaction prints the TX/RX frame in hex.
 *
 * Before flashing:
 *   - Pins come from CONFIG_DDSM_TX/RX (old project Kconfig) or set below.
 *   - Switch the HAT to "ESP32 control" (not USB control).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/i2c.h"
#include "esp_err.h"

#include "DDSM400.h"
#include "imu.h"
#include "neon.h"

/* ---------------- Hardware config ---------------- */
#define DDSM_UART          UART_NUM_2
/* Same pins as the old working project (menuconfig / sdkconfig). */
#if defined(CONFIG_DDSM_TX) && defined(CONFIG_DDSM_RX)
#define DDSM_TX_PIN        CONFIG_DDSM_TX
#define DDSM_RX_PIN        CONFIG_DDSM_RX
#else
#define DDSM_TX_PIN        19
#define DDSM_RX_PIN        18    /* copy CONFIG_DDSM_RX from old sdkconfig */
#endif
#define DDSM_TIMEOUT_MS    30

#define CONSOLE_UART       UART_NUM_0

/* BNO085 and PCF8575 share the HAT's I2C0 pins. */
#define HAT_I2C_PORT       I2C_NUM_0
#define HAT_SDA_PIN        21
#define HAT_SCL_PIN        22
static bool g_i2c_ready = false;
static bool g_imu_ok = false;

/* PCF8575 with A2/A1/A0 low. Active-low LEDs are wired to sink current. */
#define PCF8575_ADDR       0x20
#define PCF8575_ACTIVE_LOW 1
#define TURN_RIGHT         (1u << 0)  /* P00 */
#define TURN_LEFT          (1u << 1)  /* P01 */
#define HEADLIGHT          (1u << 3)  /* P03 */
#define TURN_HALF_MS       500

/* Neon pixel strip (WS2812/WS2811 data in). GPIO25 is free on the HAT. */
#define NEON_GPIO          4
#define NEON_MAX_PIXELS    150     /* sending more than the strip has is harmless */
#define NEON_TEST_LEVEL    64      /* 0..255, keep low for a first test */
static bool g_neon_ok = false;
#define DEFAULT_WHEEL_D_M  0.0745f /* from the old firmware WHEEL_DIAMETER */

#if (DDSM_TX_PIN < 0) || (DDSM_RX_PIN < 0)
#error "Set DDSM_TX_PIN / DDSM_RX_PIN to the pins used by the DDSM Driver HAT (B)"
#endif

static bool init_hat_i2c(void)
{
    if (g_i2c_ready) {
        return true;
    }

    const i2c_config_t cfg = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = HAT_SDA_PIN,
        .scl_io_num = HAT_SCL_PIN,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 400000,
    };
    if (i2c_param_config(HAT_I2C_PORT, &cfg) != ESP_OK ||
        i2c_driver_install(HAT_I2C_PORT, I2C_MODE_MASTER, 0, 0, 0) != ESP_OK) {
        return false;
    }
    /* BNO085 stretches SCL. */
    (void)i2c_set_timeout(HAT_I2C_PORT, 0xFFFFF);
    g_i2c_ready = true;
    return true;
}

static bool init_imu(void)
{
    return init_hat_i2c() &&
           (bno085_init(HAT_I2C_PORT, 0x4A) || bno085_init(HAT_I2C_PORT, 0x4B));
}

/* The console and blink task share the output mask under this mutex. */
static SemaphoreHandle_t g_pcf_mutex;
static TaskHandle_t g_turn_task;
static uint16_t g_lights_on;
static uint16_t g_turn_signal;
static TickType_t g_turn_phase_start;

static esp_err_t pcf8575_write_lights(uint16_t lights_on)
{
    const uint16_t light_pins = TURN_RIGHT | TURN_LEFT | HEADLIGHT;
    const uint16_t levels = PCF8575_ACTIVE_LOW ? (uint16_t)~lights_on
                                              : (uint16_t)(~light_pins | lights_on);
    const uint8_t ports[] = { (uint8_t)levels, (uint8_t)(levels >> 8) };
    return i2c_master_write_to_device(HAT_I2C_PORT, PCF8575_ADDR, ports, sizeof(ports),
                                      pdMS_TO_TICKS(50));
}

static void turn_signal_task(void *arg)
{
    (void)arg;
    const TickType_t half_period = pdMS_TO_TICKS(TURN_HALF_MS);

    for (;;) {
        TickType_t wait = portMAX_DELAY;
        xSemaphoreTake(g_pcf_mutex, portMAX_DELAY);
        if (g_turn_signal) {
            const TickType_t now = xTaskGetTickCount();
            const TickType_t elapsed = now - g_turn_phase_start;
            if (elapsed >= half_period) {
                const uint16_t next = g_lights_on ^ g_turn_signal;
                if (pcf8575_write_lights(next) == ESP_OK) {
                    g_lights_on = next;
                }
                g_turn_phase_start = now;
                wait = half_period;
            } else {
                wait = half_period - elapsed;
            }
        }
        xSemaphoreGive(g_pcf_mutex);
        ulTaskNotifyTake(pdTRUE, wait);
    }
}

static void command_pcf8575_led(const char *name, uint16_t turn, bool enabled)
{
    if (!init_hat_i2c() || g_turn_task == NULL) {
        printf("  PCF8575 init failed\n");
        return;
    }

    xSemaphoreTake(g_pcf_mutex, portMAX_DELAY);
    uint16_t signal = g_turn_signal;
    uint16_t next = g_lights_on;
    if (turn) {
        signal = enabled ? turn : signal & ~turn;
        if (signal != g_turn_signal) {
            next = (next & HEADLIGHT) | signal;
        }
    } else {
        next = (next & (TURN_RIGHT | TURN_LEFT)) | (enabled ? HEADLIGHT : 0);
    }
    const esp_err_t err = pcf8575_write_lights(next);
    if (err == ESP_OK) {
        g_lights_on = next;
        if (signal != g_turn_signal) {
            g_turn_signal = signal;
            g_turn_phase_start = xTaskGetTickCount();
            xTaskNotifyGive(g_turn_task);
        }
    }
    xSemaphoreGive(g_pcf_mutex);

    if (err == ESP_OK) {
        printf("  led %s -> %s\n", name, enabled ? (turn ? "BLINKING" : "ON") : "OFF");
    } else {
        printf("  PCF8575 0x%02X write failed: %s\n", PCF8575_ADDR, esp_err_to_name(err));
    }
}

/* ---------------- Bus layer ---------------- */
static bool g_verbose = true;
static ddsm_distance_state g_dist[254];
static float g_wheel_d[254];

static void print_hex(const char *tag, const uint8_t *f)
{
    if (!g_verbose) {
        return;
    }
    printf("  %s:", tag);
    for (int i = 0; i < DDSM_SIZE; i++) {
        printf(" %02X", f[i]);
    }
    printf("\n");
}

/*
 * Send one frame and wait for a reply with the same ID, the expected opcode
 * and a valid CRC. A sliding 10-byte window skips garbage and any echo of our
 * own TX frame (the echo has the request opcode, not the reply opcode).
 */
static bool ddsm_exchange(const ddsm_frame tx, uint8_t expect_op,
                          ddsm_feedback *out)
{
    uint8_t win[DDSM_SIZE];
    uint8_t raw[32];          /* every byte received, for debugging */
    int n = 0, nraw = 0;

    uart_flush_input(DDSM_UART);
    uart_write_bytes(DDSM_UART, (const char *)tx, DDSM_SIZE);
    uart_wait_tx_done(DDSM_UART, pdMS_TO_TICKS(20));
    print_hex("TX", tx);

    const TickType_t tmo = pdMS_TO_TICKS(DDSM_TIMEOUT_MS);
    const TickType_t start = xTaskGetTickCount();

    while ((xTaskGetTickCount() - start) < tmo) {
        TickType_t left = tmo - (xTaskGetTickCount() - start);
        uint8_t b;

        if (uart_read_bytes(DDSM_UART, &b, 1, left ? left : 1) != 1) {
            continue;
        }
        if (nraw < (int)sizeof(raw)) {
            raw[nraw] = b;
        }
        nraw++;

        if (n < DDSM_SIZE) {
            win[n++] = b;
        } else {
            memmove(win, win + 1, DDSM_SIZE - 1);
            win[DDSM_SIZE - 1] = b;
        }
        if (n == DDSM_SIZE && ddsm_decode(win, tx[0], expect_op, out)) {
            print_hex("RX", win);
            return true;
        }
    }

    if (g_verbose) {
        printf("  RX: timeout, %d byte(s):", nraw);
        for (int i = 0; i < nraw && i < (int)sizeof(raw); i++) {
            printf(" %02X", raw[i]);
        }
        printf("\n");
    }
    return false;
}

static void ddsm_uart_init(void)
{
    const uart_config_t cfg = {
        .baud_rate = DDSM_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(DDSM_UART, 512, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(DDSM_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(DDSM_UART, DDSM_TX_PIN, DDSM_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

/* ---------------- Console helpers ---------------- */
/* A key typed to stop a running log is kept here and becomes the first
 * character of the next command, so typing "ramp ..." directly works. */
static int g_pending_ch = -1;

static int read_line(char *buf, int max)
{
    int len = 0;

    if (g_pending_ch >= 32 && g_pending_ch < 127 && max > 1) {
        buf[len++] = (char)g_pending_ch;
        putchar(g_pending_ch);
        fflush(stdout);
    }
    g_pending_ch = -1;

    for (;;) {
        uint8_t c;
        /* Wait forever for the first char, then end the line after 100 ms idle
         * (works with terminals that do not send CR/LF). */
        TickType_t wait = (len == 0) ? portMAX_DELAY : pdMS_TO_TICKS(100);

        if (uart_read_bytes(CONSOLE_UART, &c, 1, wait) != 1) {
            if (len > 0) {
                putchar('\n');
                buf[len] = '\0';
                return len;
            }
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (len == 0) {
                continue;
            }
            putchar('\n');
            buf[len] = '\0';
            return len;
        }
        if ((c == 8 || c == 127) && len > 0) {
            len--;
            printf("\b \b");
        } else if (c >= 32 && c < 127 && len < max - 1) {
            buf[len++] = (char)c;
            putchar(c);
        }
        fflush(stdout);
    }
}

static int parse_id(const char *s)
{
    char *end;
    long v = strtol(s, &end, 0);
    if (*end != '\0' || v < 1 || v > 253) {
        printf("  bad id '%s' (1..253)\n", s);
        return -1;
    }
    return (int)v;
}

static int parse_mode(const char *s)
{
    if (!strcasecmp(s, "open")) return DDSM_OPEN;
    if (!strcasecmp(s, "cur"))  return DDSM_CURRENT;
    if (!strcasecmp(s, "spd"))  return DDSM_SPEED;
    if (!strcasecmp(s, "pos"))  return DDSM_POSITION;

    char *end;
    long v = strtol(s, &end, 10);
    return (*end == '\0' && v >= 0 && v <= 3) ? (int)v : -1;
}

static const char *alarm_name(uint8_t a)
{
    switch (a) {
    case DDSM_ALARM_NONE:            return "none";
    case DDSM_ALARM_OVERCURRENT:     return "overcurrent";
    case DDSM_ALARM_OVERLOAD:        return "overload/stall";
    case DDSM_ALARM_OVERTEMPERATURE: return "overtemperature";
    default:                         return "hw/connect";
    }
}

static void print_status(uint8_t id)
{
    float rpm, amp;
    uint8_t temp, faults;

    if (get_speed(id, &rpm) && get_current(id, &amp) &&
        get_temperature(id, &temp)) {
        printf("  speed=%.1f rpm  current=%.3f A  temp=%u C\n", rpm, amp, temp);
    } else {
        printf("  no cached status (send spd/raw first, or motor faulted)\n");
    }

    if (get_fault_flags(id, &faults)) {
        printf("  faults=0x%02X  alarm=%s  enabled=%d\n", faults,
               alarm_name(GetAlarmType(id)), servo_is_enabled(id));
    }
}

static void print_help(void)
{
    printf(
        "\nCommands (id = 1..253):\n"
        "  on <id> [open|cur|spd|pos]  servo_on_mode (default spd)\n"
        "  off <id>                    servo_off\n"
        "  spd <id> <rpm> [accel]      set_speed_soft, rpm<0 = reverse\n"
        "  raw <id> <value>            set_mode_raw (value in current mode)\n"
        "  stop <id>                   stop (speed 0, stays enabled)\n"
        "  estop <id>                  stop_emergency (disable)\n"
        "  fb <id>                     cached feedback + alarm\n"
        "  pos <id>                    get_position_raw\n"
        "  dist <id> [wheel_d_m]       get_distance\n"
        "  dreset <id>                 distance_reset\n"
        "  mode <id>                   query current mode (0x75)\n"
        "  scan [max_id]               find motors (sends DISABLE)\n"
        "  pins <tx> <rx>              change motor UART pins at runtime\n"
        "  setid <new_id>              change ID (ONE motor on bus!)\n"
        "  watch <id> <raw> [s]        resend raw every 200 ms, print feedback\n"
        "  fwd <rpm> [accel]           robot forward (ID2 +, ID1 -), accel default 10\n"
        "  ramp <rpm> [ms] [accel]     auto-enables both, ramp, hold + log until a key\n"
        "  on | off                    (no id) enable / disable both motors\n"
        "  imu [s]                     BNO085 yaw/pitch/roll + yaw rate (key = stop)\n"
        "  imu0                        set current heading as yaw 0\n"
        "  yaw [ms]                    print only yaw (default every 100 ms, key = stop)\n"
        "  start                       set LED strip to green\n"
        "  stop                        set LED strip to yellow\n"
        "  running                     set LED strip to blue\n"
        "  warning                     set LED strip to red\n"
        "  led (R, G, B)               set LED strip to custom RGB (0..255)\n"
        "  led right on|off            turn right signal on/off (PCF8575 P00)\n"
        "  led left on|off             turn left signal on/off (PCF8575 P01)\n"
        "  led on | led off            turn headlight on/off (PCF8575 P03)\n"
        "  pulse                       fade the current LED colour up and down\n"
        "  blink                       flash the current LED colour twice per cycle\n"
        "  scan led                    bounce the current colour between both ends\n"
        "  both <rpm> [accel]          same rpm on both motors (spin in place)\n"
        "  log on|off                  show/hide TX/RX frames\n"
        "  help\n\n");
}

/* ---------------- Command handlers ---------------- */
static void cmd_mode_query(uint8_t id)
{
    ddsm_frame tx;
    ddsm_feedback rx;

    if (ddsm_query(tx, id, DDSM_MODE_QUERY) &&
        ddsm_exchange(tx, DDSM_MODE_REPLY, &rx)) {
        printf("  id %u mode=%u\n", id, rx.mode);
    } else {
        printf("  id %u: no reply\n", id);
    }
}

static void cmd_scan(int max_id)
{
    /* DISABLE (0xA0 09) is the command the old firmware used at boot; it never moves the motor. */
    printf("  scanning 1..%d with DISABLE (TX %d, RX %d, %d baud)\n",
           max_id, DDSM_TX_PIN, DDSM_RX_PIN, DDSM_BAUD);

    int found = 0;
    for (int id = 1; id <= max_id; id++) {
        ddsm_frame tx;
        ddsm_feedback rx;

        printf("  id %d:\n", id);
        if (ddsm_mode(tx, (uint8_t)id, DDSM_DISABLE) &&
            ddsm_exchange(tx, DDSM_SWITCH_REPLY, &rx)) {
            printf("  -> FOUND id %d\n", id);
            found++;
        }
    }
    printf("  scan done, %d motor(s) found\n", found);
}

static void cmd_setid(uint8_t new_id)
{
    ddsm_frame tx;

    if (!ddsm_set_id_frame(tx, new_id)) {
        printf("  bad id\n");
        return;
    }
    printf("  sending set-ID frame 5x (only ONE motor must be connected)\n");
    for (int i = 0; i < 5; i++) {
        uart_write_bytes(DDSM_UART, (const char *)tx, DDSM_SIZE);
        uart_wait_tx_done(DDSM_UART, pdMS_TO_TICKS(20));
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    print_hex("TX", tx);
    printf("  done, verify with: mode %u\n", new_id);
}

/* ---------------- Robot drive helpers ---------------- */
#define FWD_DEFAULT_ACCEL  10      /* DATA[6]; driver header: ms per RPM. Tune by test */
#define RAMP_STEP_MS       50

static float g_fwd_rpm = 0.0f;     /* last robot-forward target */

/* Print why a speed command failed (runs only after a failure). */
static void explain_fail(uint8_t id, bool was_enabled, float rpm)
{
    uint8_t f;

    if (!was_enabled) {
        printf("  ID%u not enabled -> run: on %u\n", id, id);
    } else if (fabsf(rpm) > 380.0f) {
        printf("  ID%u rpm %.1f out of range (max 380)\n", id, rpm);
    } else if (get_fault_flags(id, &f) && f != 0U) {
        printf("  ID%u fault=0x%02X (%s)%s%s%s%s%s%s\n", id, f,
               alarm_name(GetAlarmType(id)),
               (f & DDSM_HALL)         ? " HALL" : "",
               (f & DDSM_OVERCURRENT)  ? " OVERCURRENT" : "",
               (f & DDSM_STALL)        ? " STALL" : "",
               (f & DDSM_OVERHEAT)     ? " OVERHEAT" : "",
               (f & DDSM_DISCONNECTED) ? " DISCONNECTED" : "",
               (f & DDSM_VOLTAGE)      ? " VOLTAGE" : "");
    } else {
        printf("  ID%u no valid reply (timeout/CRC)\n", id);
    }
}

/* Robot forward: ID2 +rpm, ID1 mounted mirrored so it gets -rpm.
 * If either motor fails, both are disabled so the robot cannot veer. */
static bool fwd_send(float rpm, uint8_t acc)
{
    float rpm2 = rpm;
    float rpm1 = -rpm;
    bool en2 = servo_is_enabled(2);
    bool en1 = servo_is_enabled(1);

    bool ok2 = set_speed_soft(2, fabsf(rpm2), acc, rpm2 >= 0.0f);
    bool ok1 = set_speed_soft(1, fabsf(rpm1), acc, rpm1 >= 0.0f);

    if (ok1 && ok2) {
        g_fwd_rpm = rpm;
        return true;
    }
    if (!ok2) explain_fail(2, en2, rpm2);
    if (!ok1) explain_fail(1, en1, rpm1);

    (void)stop_emergency(1);
    (void)stop_emergency(2);
    g_fwd_rpm = 0.0f;
    printf("  -> both motors disabled, run 'on 1' and 'on 2' again\n");
    return false;
}

/* Enable (speed loop) every drive motor that is not enabled yet.
 * ENABLE stops a motor, so the ramp restarts from 0 when anything changed. */
static bool ensure_both_on(void)
{
    static const uint8_t ids[] = { 1, 2 };
    bool ok = true, changed = false;

    for (size_t i = 0; i < sizeof(ids); i++) {
        if (!servo_is_enabled(ids[i])) {
            /* DISABLE first: it clears a latched fault (e.g. STALL 0x08),
             * otherwise the motor keeps reporting it after ENABLE. */
            (void)servo_off(ids[i]);
            bool r = servo_on_mode(ids[i], DDSM_SPEED);
            printf("  auto on %u (speed loop) -> %s\n", ids[i], r ? "OK" : "FAIL");
            ok = ok && r;
            changed = true;
        }
    }
    if (changed) {
        g_fwd_rpm = 0.0f;
    }
    return ok;
}

/* One log line: command, speed, current, raw angle and distance of both wheels.
 * ID1 is mirrored, so its values are negated (both + when the robot goes forward).
 * Distance uses the same state as 'dist' ('dreset 1' / 'dreset 2' zero it). */
static void log_line(int t_ms, float cmd)
{
    float s2 = 0.0f, s1 = 0.0f, a2 = 0.0f, a1 = 0.0f;
    (void)get_speed(2, &s2);
    (void)get_speed(1, &s1);
    (void)get_current(2, &a2);
    (void)get_current(1, &a1);

    float t2, d2 = 0.0f, t1, d1 = 0.0f;
    ddsm_feedback f2 = {0}, f1 = {0};
    bool odo = get_distance(2, DEFAULT_WHEEL_D_M, &g_dist[2], &t2, &d2, &f2) &&
               get_distance(1, DEFAULT_WHEEL_D_M, &g_dist[1], &t1, &d1, &f1);

    printf("  t=%5dms cmd=%6.1f | ID2 %6.1f rpm %5.2f A | ID1 %6.1f rpm %5.2f A",
           t_ms, cmd, s2, a2, -s1, -a1);
    if (g_imu_ok) {
        bno085_poll();
        const bno085_data_t *im = bno085_get();
        printf(" | yaw=%+7.2f gz=%+6.1f", im->yaw_deg, im->gyro_z_dps);
    }
    if (odo) {
        printf(" | pos2=%5u pos1=%5u | d2=%+.3f d1=%+.3f robot=%+.3f m\n",
               f2.position_raw, f1.position_raw, d2, -d1, (d2 - d1) * 0.5f);
    } else {
        printf(" | odometry FAIL\n");
    }
}

/* True if the user pressed a key in the serial monitor (non-blocking). */
static bool key_pressed(void)
{
    uint8_t ch;
    if (uart_read_bytes(CONSOLE_UART, &ch, 1, 0) > 0) {
        g_pending_ch = ch;      /* keep it for the next command line */
        return true;
    }
    return false;
}

typedef enum {
    LED_EFFECT_NONE,
    LED_EFFECT_PULSE,
    LED_EFFECT_BLINK,
    LED_EFFECT_SCAN,
} led_effect_t;

#define LED_FRAME_MS 50
#define LED_SCAN_FRAME_MS 20
#define LED_SCAN_PIXELS 70
#define LED_SCAN_WIDTH 18
#define LED_PULSE_MIN_PERCENT 5

static SemaphoreHandle_t g_led_mutex;
static TaskHandle_t g_led_task;
/* The console and effect task access this state under g_led_mutex. */
static struct {
    uint8_t r, g, b;
    led_effect_t effect;
    TickType_t started_at;
} g_led = { .r = NEON_TEST_LEVEL };

static bool neon_effect_pulse(uint32_t frame)
{
    const unsigned half_cycle = 1000 / LED_FRAME_MS;
    unsigned step = frame % (2 * half_cycle);
    if (step > half_cycle) {
        step = 2 * half_cycle - step;
    }
    unsigned level = LED_PULSE_MIN_PERCENT +
                     (100 - LED_PULSE_MIN_PERCENT) * step / half_cycle;
    return neon_fill(g_led.r * level / 100, g_led.g * level / 100, g_led.b * level / 100, 0);
}

static bool neon_effect_blink(uint32_t frame)
{
    unsigned step = frame % (1300 / LED_FRAME_MS);
    bool lit = step < 100 / LED_FRAME_MS ||
               (step >= 200 / LED_FRAME_MS && step < 300 / LED_FRAME_MS);
    return neon_fill(lit ? g_led.r : 0, lit ? g_led.g : 0, lit ? g_led.b : 0, 0);
}

static bool neon_effect_scan(uint32_t frame)
{
    const int last = LED_SCAN_PIXELS - LED_SCAN_WIDTH;
    int first = (int)(frame % (2 * last));
    if (first > last) {
        first = 2 * last - first;
    }
    return neon_span(g_led.r, g_led.g, g_led.b, first, LED_SCAN_WIDTH);
}

static void led_effect_task(void *arg)
{
    (void)arg;
    TickType_t wait = portMAX_DELAY;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, wait);
        xSemaphoreTake(g_led_mutex, portMAX_DELAY);
        TickType_t frame_ticks = g_led.effect == LED_EFFECT_SCAN
                                     ? pdMS_TO_TICKS(LED_SCAN_FRAME_MS)
                                     : pdMS_TO_TICKS(LED_FRAME_MS);
        uint32_t frame = (xTaskGetTickCount() - g_led.started_at) / frame_ticks;
        bool ok = true;
        switch (g_led.effect) {
        case LED_EFFECT_PULSE:
            ok = neon_effect_pulse(frame);
            break;
        case LED_EFFECT_BLINK:
            ok = neon_effect_blink(frame);
            break;
        case LED_EFFECT_SCAN:
            ok = neon_effect_scan(frame);
            break;
        case LED_EFFECT_NONE:
            break;
        }
        if (!ok) {
            g_led.effect = LED_EFFECT_NONE;
        }
        wait = g_led.effect == LED_EFFECT_NONE ? portMAX_DELAY : frame_ticks;
        if (g_led.effect == LED_EFFECT_SCAN) {
            TickType_t elapsed = xTaskGetTickCount() - g_led.started_at;
            wait = frame_ticks - elapsed % frame_ticks;
        }
        xSemaphoreGive(g_led_mutex);
        if (!ok) {
            printf("  LED effect stopped: transmit failed\n");
        }
    }
}

static void start_led_effect(led_effect_t effect, const char *name)
{
    if (g_led_task == NULL) {
        printf("  LED effects unavailable\n");
        return;
    }

    xSemaphoreTake(g_led_mutex, portMAX_DELAY);
    g_led.effect = effect;
    g_led.started_at = xTaskGetTickCount();
    xSemaphoreGive(g_led_mutex);
    xTaskNotifyGive(g_led_task);
    if (effect == LED_EFFECT_SCAN) {
        printf("  LED effect: %s (pixels 1..%d)\n", name, LED_SCAN_PIXELS);
    } else {
        printf("  LED effect: %s\n", name);
    }
}

static void set_led_color(uint8_t r, uint8_t g, uint8_t b)
{
    if (!g_neon_ok) {
        printf("  LED strip not initialised\n");
        return;
    }
    if (g_led_mutex != NULL) {
        xSemaphoreTake(g_led_mutex, portMAX_DELAY);
    }
    g_led.effect = LED_EFFECT_NONE;
    g_led.r = r;
    g_led.g = g;
    g_led.b = b;
    bool ok = neon_fill(r, g, b, 0);
    if (g_led_mutex != NULL) {
        xSemaphoreGive(g_led_mutex);
    }
    printf("  LED R=%d G=%d B=%d on %d px (GPIO%d) -> %s\n",
           r, g, b, NEON_MAX_PIXELS, NEON_GPIO, ok ? "OK" : "FAIL");
}

static bool parse_led_rgb(const char *args, uint8_t rgb[3])
{
    args += strspn(args, " \t");
    if (*args != '(') {
        return false;
    }
    args++;

    for (int i = 0; i < 3; i++) {
        char *end;
        long value = strtol(args, &end, 10);
        if (end == args || value < 0 || value > 255) {
            return false;
        }
        end += strspn(end, " \t");
        if (*end != (i == 2 ? ')' : ',')) {
            return false;
        }
        rgb[i] = (uint8_t)value;
        args = end + 1;
    }

    return args[strspn(args, " \t")] == '\0';
}

static void handle(char *line)
{
    /* Parse the RGB tuple before splitting other commands at whitespace. */
    line += strspn(line, " \t");
    if (!strncmp(line, "led", 3) && line[3 + strspn(line + 3, " \t")] == '(') {
        uint8_t rgb[3];
        if (parse_led_rgb(line + 3, rgb)) {
            set_led_color(rgb[0], rgb[1], rgb[2]);
        } else {
            printf("  usage: led (R, G, B), each value 0..255\n");
        }
        return;
    }

    char *argv[5];
    int argc = 0;

    for (char *t = strtok(line, " \t"); t && argc < 5; t = strtok(NULL, " \t")) {
        argv[argc++] = t;
    }
    if (argc == 0) {
        return;
    }

    const char *c = argv[0];
    if (!strcmp(c, "led")) {
        if (argc == 3 && (!strcmp(argv[2], "on") || !strcmp(argv[2], "off"))) {
            const bool enabled = !strcmp(argv[2], "on");
            if (!strcmp(argv[1], "right")) {
                command_pcf8575_led(argv[1], TURN_RIGHT, enabled);
                return;
            }
            if (!strcmp(argv[1], "left")) {
                command_pcf8575_led(argv[1], TURN_LEFT, enabled);
                return;
            }
        }
        if (argc == 2 && (!strcmp(argv[1], "on") || !strcmp(argv[1], "off"))) {
            command_pcf8575_led(argv[1], 0, !strcmp(argv[1], "on"));
            return;
        }
        printf("  usage: led right on|off, led left on|off, led on|off, led (R, G, B)\n");
        return;
    }

    if (!strcmp(c, "help")) { print_help(); return; }

    if (!strcmp(c, "log") && argc >= 2) {
        g_verbose = !strcasecmp(argv[1], "on");
        printf("  log %s\n", g_verbose ? "on" : "off");
        return;
    }

    if (!strcmp(c, "scan")) {
        if (argc >= 2 && !strcmp(argv[1], "led")) {
            if (argc == 2) {
                start_led_effect(LED_EFFECT_SCAN, "scan led");
            } else {
                printf("  usage: scan led\n");
            }
            return;
        }
        int max_id = (argc >= 2) ? atoi(argv[1]) : 10;
        cmd_scan(max_id < 1 ? 1 : (max_id > 253 ? 253 : max_id));
        return;
    }

    if (!strcmp(c, "setid") && argc >= 2) {
        int id = parse_id(argv[1]);
        if (id > 0) cmd_setid((uint8_t)id);
        return;
    }

    if (!strcmp(c, "pins") && argc >= 3) {
        int txp = atoi(argv[1]), rxp = atoi(argv[2]);
        esp_err_t e = uart_set_pin(DDSM_UART, txp, rxp,
                                   UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
        printf("  pins TX=%d RX=%d -> %s\n", txp, rxp, esp_err_to_name(e));
        return;
    }
    if (!strcmp(c, "both") && argc >= 2) {
        float rpm = strtof(argv[1], NULL);
        uint8_t acc = (argc >= 3) ? (uint8_t)atoi(argv[2]) : FWD_DEFAULT_ACCEL;
        bool ok2 = set_speed_soft(2, fabsf(rpm), acc, rpm >= 0.0f);
        bool ok1 = set_speed_soft(1, fabsf(rpm), acc, rpm >= 0.0f);
        printf("  both %.1f rpm accel=%u -> ID2 %s, ID1 %s\n",
               rpm, acc, ok2 ? "OK" : "FAIL", ok1 ? "OK" : "FAIL");
        print_status(2);
        print_status(1);
        return;
    }

    /* fwd <rpm> [accel]: motor-side ramp using DATA[6] */
    if (!strcmp(c, "fwd") && argc >= 2) {
        float rpm = strtof(argv[1], NULL);
        uint8_t acc = (argc >= 3) ? (uint8_t)atoi(argv[2]) : FWD_DEFAULT_ACCEL;
        bool ok = fwd_send(rpm, acc);
        printf("  fwd %.1f rpm accel=%u -> %s\n", rpm, acc, ok ? "OK" : "FAIL");
        print_status(2);
        print_status(1);
        return;
    }

    /* ramp <rpm> [ms] [accel]: ESP32-side linear ramp from the last fwd target,
     * one command every 50 ms, prints actual wheel speeds (vehicle direction).
     * The motor accel (DATA[6]) smooths each 50 ms step; it is computed
     * automatically unless given as the 3rd argument (0 = off). */
    if (!strcmp(c, "ramp") && argc >= 2) {
        if (!ensure_both_on()) {
            printf("  cannot enable motors, ramp aborted\n");
            return;
        }
        float target = strtof(argv[1], NULL);
        int ms = (argc >= 3) ? atoi(argv[2]) : 1000;
        if (ms < RAMP_STEP_MS) ms = RAMP_STEP_MS;

        int steps = ms / RAMP_STEP_MS;
        float start = g_fwd_rpm;

        /* Driver header: DATA[6] = ms per RPM (verify on hardware). */
        float rpm_per_step = fabsf(target - start) / (float)steps;
        uint8_t acc = 0;
        if (rpm_per_step > 0.01f) {
            float a = (float)RAMP_STEP_MS / rpm_per_step;
            acc = (a > 255.0f) ? 255 : (uint8_t)a;
        }
        if (argc >= 4) {
            acc = (uint8_t)atoi(argv[3]);
        }

        float rpm_per_s = fabsf(target - start) * 1000.0f / (float)ms;
        printf("  ramp %.1f -> %.1f rpm in %d ms (%.0f rpm/s, %.2f m/s^2), motor accel=%u\n",
               start, target, ms, rpm_per_s,
               rpm_per_s * 3.14159265f * DEFAULT_WHEEL_D_M / 60.0f, acc);

        bool old = g_verbose;
        g_verbose = false;
        TickType_t t0 = xTaskGetTickCount(), wake = t0;
        bool ok = true;

        /* 1) Ramp phase: new command every 50 ms. */
        for (int i = 1; i <= steps && ok; i++) {
            float cmd = start + (target - start) * (float)i / (float)steps;
            ok = fwd_send(cmd, acc);
            if (ok) {
                log_line((int)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS), cmd);
                vTaskDelayUntil(&wake, pdMS_TO_TICKS(RAMP_STEP_MS));
            }
        }

        /* 2) Hold phase: keep the target and keep logging every 100 ms
         *    until a key is pressed. The motors keep running at the target. */
        if (ok) {
            printf("  -- holding %.1f rpm, press any key to stop logging --\n", target);
            (void)uart_flush_input(CONSOLE_UART);
            while (ok && !key_pressed()) {
                vTaskDelayUntil(&wake, pdMS_TO_TICKS(100));
                ok = fwd_send(target, 0);
                if (ok) {
                    log_line((int)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS), target);
                }
            }
            printf("  -- log stopped, motors still at %.1f rpm (ramp 0 1000 to stop) --\n",
                   g_fwd_rpm);
        }
        g_verbose = old;
        return;
    }

    /* imu [s]: print IMU heading every 100 ms until a key is pressed (or s seconds). */
    if (!strcmp(c, "imu")) {
        if (!g_imu_ok) {
            g_imu_ok = init_imu();
            if (!g_imu_ok) {
                printf("  BNO085 not found on SDA=%d SCL=%d (0x4A/0x4B)\n",
                       HAT_SDA_PIN, HAT_SCL_PIN);
                return;
            }
        }
        int secs = (argc >= 2) ? atoi(argv[1]) : 0;   /* 0 = until key */
        TickType_t t0 = xTaskGetTickCount(), wake = t0;
        (void)uart_flush_input(CONSOLE_UART);
        for (int i = 0; secs == 0 || i < secs * 10; i++) {
            bno085_poll();
            const bno085_data_t *im = bno085_get();
            printf("  t=%5dms yaw=%+7.2f pitch=%+6.2f roll=%+6.2f gz=%+7.2f dps acc=%u n=%lu\n",
                   (int)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS),
                   im->yaw_deg, im->pitch_deg, im->roll_deg, im->gyro_z_dps,
                   im->accuracy, (unsigned long)im->count);
            if (key_pressed()) break;
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(100));
        }
        return;
    }
    /* yaw [ms]: print only the yaw angle, every 100 ms by default, until a key is pressed. */
    if (!strcmp(c, "yaw")) {
        if (!g_imu_ok) {
            printf("  IMU not running\n");
            return;
        }
        int period = (argc >= 2) ? atoi(argv[1]) : 100;
        if (period < 10) period = 10;
        TickType_t wake = xTaskGetTickCount();
        (void)uart_flush_input(CONSOLE_UART);
        while (!key_pressed()) {
            bno085_poll();
            printf("yaw: %+7.2f\n", bno085_get()->yaw_deg);
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(period));
        }
        return;
    }
    if (!strcmp(c, "imu0")) {
        if (g_imu_ok) {
            bno085_poll();
            bno085_zero_yaw();
            printf("  yaw zeroed\n");
        } else {
            printf("  IMU not running, type 'imu' first\n");
        }
        return;
    }

    if (argc == 1) {
        static const struct {
            const char *name;
            uint8_t r, g, b;
        } led_commands[] = {
            { "start",     0, 128,   0 },
            { "stop",    255, 255,   0 },
            { "running",   0,   0, 255 },
            { "warning", 255,   0,   0 },
        };
        for (size_t i = 0; i < sizeof(led_commands) / sizeof(led_commands[0]); i++) {
            if (strcmp(c, led_commands[i].name)) {
                continue;
            }
            set_led_color(led_commands[i].r, led_commands[i].g, led_commands[i].b);
            return;
        }
        static const struct {
            const char *name;
            led_effect_t effect;
        } effect_commands[] = {
            { "pulse", LED_EFFECT_PULSE },
            { "blink", LED_EFFECT_BLINK },
        };
        for (size_t i = 0; i < sizeof(effect_commands) / sizeof(effect_commands[0]); i++) {
            if (!strcmp(c, effect_commands[i].name)) {
                start_led_effect(effect_commands[i].effect, effect_commands[i].name);
                return;
            }
        }
    }

    /* on / off without an id: both drive motors. */
    if (!strcmp(c, "on") && argc == 1) {
        (void)servo_off(1);             /* force a clean re-enable of both */
        (void)servo_off(2);
        printf("  both motors -> %s\n", ensure_both_on() ? "ON (speed loop)" : "FAIL");
        return;
    }
    if (!strcmp(c, "off") && argc == 1) {
        bool a = servo_off(2), b = servo_off(1);
        g_fwd_rpm = 0.0f;
        printf("  both motors off -> ID2 %s, ID1 %s\n", a ? "OK" : "FAIL", b ? "OK" : "FAIL");
        return;
    }

    /* All remaining commands need <id>. */
    if (argc < 2) {
        printf("  missing id, type 'help'\n");
        return;
    }
    int id = parse_id(argv[1]);
    if (id < 0) {
        return;
    }

    if (!strcmp(c, "on")) {
        int mode = (argc >= 3) ? parse_mode(argv[2]) : DDSM_SPEED;
        if (mode < 0) { printf("  bad mode\n"); return; }
        printf("  servo_on_mode(%d, %d) -> %s\n", id, mode,
               servo_on_mode(id, (uint8_t)mode) ? "OK" : "FAIL");

    } else if (!strcmp(c, "off")) {
        printf("  servo_off -> %s\n", servo_off(id) ? "OK" : "FAIL (still locked out)");

    } else if (!strcmp(c, "spd") && argc >= 3) {
        float rpm = strtof(argv[2], NULL);
        uint8_t acc = (argc >= 4) ? (uint8_t)atoi(argv[3]) : 0;
        bool ok = set_speed_soft(id, fabsf(rpm), acc, rpm >= 0.0f);
        printf("  set_speed_soft(%d, %.1f, %u) -> %s\n", id, rpm, acc, ok ? "OK" : "FAIL");
        print_status(id);

    } else if (!strcmp(c, "raw") && argc >= 3) {
        int16_t v = (int16_t)strtol(argv[2], NULL, 0);
        printf("  set_mode_raw(%d, %d) -> %s\n", id, v,
               set_mode_raw(id, v) ? "OK" : "FAIL");
        print_status(id);

    } else if (!strcmp(c, "stop")) {
        printf("  stop -> %s\n", stop(id) ? "OK" : "FAIL");
        print_status(id);

    } else if (!strcmp(c, "estop")) {
        printf("  stop_emergency -> %s\n", stop_emergency(id) ? "OK" : "FAIL");

    } else if (!strcmp(c, "fb")) {
        print_status(id);

    } else if (!strcmp(c, "pos")) {
        uint16_t p;
        if (get_position_raw(id, &p)) {
            printf("  position_raw=%u (%.1f deg)\n", p, p * 360.0f / 32768.0f);
        } else {
            printf("  get_position_raw FAIL\n");
        }

    } else if (!strcmp(c, "dist")) {
        if (argc >= 3) g_wheel_d[id] = strtof(argv[2], NULL);
        if (g_wheel_d[id] <= 0.0f) g_wheel_d[id] = DEFAULT_WHEEL_D_M;

        float trav, disp;
        ddsm_feedback fb;
        if (get_distance(id, g_wheel_d[id], &g_dist[id], &trav, &disp, &fb)) {
            printf("  D=%.3f m  turns=%ld pos=%u  travelled=%.4f m  displacement=%.4f m\n",
                   g_wheel_d[id], (long)fb.turns, fb.position_raw, trav, disp);
        } else {
            printf("  get_distance FAIL\n");
        }

    } else if (!strcmp(c, "dreset")) {
        distance_reset(&g_dist[id]);
        printf("  distance state reset\n");

    } else if (!strcmp(c, "mode")) {
        cmd_mode_query(id);

    } else if (!strcmp(c, "watch") && argc >= 3) {
        /* watch <id> <raw> [seconds]: resend raw every 200 ms and print feedback.
         * The motor keeps the last raw value afterwards. */
        int16_t v = (int16_t)strtol(argv[2], NULL, 0);
        int secs = (argc >= 4) ? atoi(argv[3]) : 3;
        bool old = g_verbose;
        g_verbose = false;
        for (int i = 0; i < secs * 5; i++) {
            if (!set_mode_raw(id, v)) {
                printf("  FAIL\n");
                break;
            }
            float rpm = 0.0f, amp = 0.0f;
            (void)get_speed(id, &rpm);
            (void)get_current(id, &amp);
            printf("  t=%4dms raw=%d  speed=%6.1f rpm  current=%.3f A\n",
                   i * 200, v, rpm, amp);
            vTaskDelay(pdMS_TO_TICKS(200));
        }
        g_verbose = old;

    } else {
        printf("  unknown/incomplete command, type 'help'\n");
    }
}

static void console_task(void *arg)
{
    (void)arg;
    char line[64];

    printf("\nDDSM test console, motor UART TX=%d RX=%d %d baud\n",
           DDSM_TX_PIN, DDSM_RX_PIN, DDSM_BAUD);
    print_help();
    for (;;) {
        printf("ddsm> ");
        fflush(stdout);
        read_line(line, sizeof(line));
        handle(line);
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(uart_driver_install(CONSOLE_UART, 256, 0, 0, NULL, 0));
    ddsm_uart_init();
    servo_init(ddsm_exchange);

    const esp_err_t pcf_status = init_hat_i2c() ? pcf8575_write_lights(0) : ESP_FAIL;
    printf("PCF8575 0x%02X %s\n", PCF8575_ADDR, esp_err_to_name(pcf_status));
    g_pcf_mutex = xSemaphoreCreateMutex();
    if (g_pcf_mutex != NULL &&
        xTaskCreate(turn_signal_task, "turn_signal", 3072, NULL, 4, &g_turn_task) != pdPASS) {
        vSemaphoreDelete(g_pcf_mutex);
        g_pcf_mutex = NULL;
    }

    g_imu_ok = init_imu();
    printf("BNO085 %s (SDA=%d SCL=%d)\n", g_imu_ok ? "OK" : "not found",
           HAT_SDA_PIN, HAT_SCL_PIN);

    g_neon_ok = neon_init(NEON_GPIO, NEON_MAX_PIXELS);
    if (g_neon_ok) {
        (void)neon_fill(NEON_TEST_LEVEL, 0, 0, 0);    /* power-on test: red */
        g_led_mutex = xSemaphoreCreateMutex();
        if (g_led_mutex != NULL &&
            xTaskCreate(led_effect_task, "led_effect", 3072, NULL, 4, &g_led_task) != pdPASS) {
            vSemaphoreDelete(g_led_mutex);
            g_led_mutex = NULL;
        }
    }
    printf("LED strip %s (GPIO%d)\n", g_neon_ok ? "OK, red" : "init FAIL", NEON_GPIO);

    xTaskCreate(console_task, "ddsm_cli", 8192, NULL, 5, NULL);
}
