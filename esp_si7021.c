#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "driver/i2c_master.h"
#include "esp_at.h"
#include "esp_i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "esp_si7021.h"

#define SI7021_DEFAULT_I2C_PORT   0
#define SI7021_DEFAULT_SDA_GPIO   8
#define SI7021_DEFAULT_SCL_GPIO   9
#define SI7021_DEFAULT_ADDR       0x40
#define SI7021_DEFAULT_I2C_HZ     400000UL

#define SI7021_CMD_MEAS_RH_NOHOLD 0xF5
#define SI7021_CMD_MEAS_T_NOHOLD  0xF3
#define SI7021_CMD_READ_PREV_T    0xE0
#define SI7021_CMD_READ_USER1     0xE7
#define SI7021_CMD_WRITE_USER1    0xE6
#define SI7021_CMD_SOFT_RESET     0xFE

#define SI7021_RH_MAX_TIME_US     25000LL
#define SI7021_T_MAX_TIME_US      15000LL
#define SI7021_RESET_TIME_US      20000LL
#define SI7021_XFER_TIMEOUT_MS    50

typedef enum {
    SI7021_PENDING_NONE = 0,
    SI7021_PENDING_HUMIDITY,
    SI7021_PENDING_TEMPERATURE,
} si7021_pending_t;

static const char *TAG = "esp_si7021";

static bool s_initialized = false;
static bool s_log_enabled = false;
static bool s_at_enabled = false;
static bool s_configured = false;
static bool s_bus_owned = false;
static esp_si7021_config_t s_cfg = {0};
static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;
static si7021_pending_t s_pending = SI7021_PENDING_NONE;
static int64_t s_ready_at_us = 0;
static int64_t s_reset_ready_at_us = 0;
static StaticSemaphore_t s_lock_buffer;
static SemaphoreHandle_t s_lock = NULL;

#define SI_LOGI(...) do { if (s_log_enabled) ESP_LOGI(TAG, __VA_ARGS__); } while (0)

static esp_err_t register_at_commands(void);
static void unregister_at_commands(void);
static void handle_at_si7021_query(const char *param);
static void handle_at_si7021(const char *param);

static char *trim_ws(char *s)
{
    if (s == NULL) return NULL;
    while (*s != '\0' && isspace((unsigned char)*s)) s++;
    size_t n = strlen(s);
    while (n > 0 && isspace((unsigned char)s[n - 1])) {
        s[n - 1] = '\0';
        n--;
    }
    return s;
}

static bool ci_equals(const char *a, const char *b)
{
    if (a == NULL || b == NULL) return false;
    while (*a != '\0' && *b != '\0') {
        if (toupper((unsigned char)*a) != toupper((unsigned char)*b)) return false;
        a++;
        b++;
    }
    return *a == '\0' && *b == '\0';
}

static bool parse_u32(const char *text, uint32_t *out_value)
{
    if (text == NULL || out_value == NULL) return false;
    char *end = NULL;
    unsigned long value = strtoul(text, &end, 0);
    if (end == text || *end != '\0' || value > UINT32_MAX) return false;
    *out_value = (uint32_t)value;
    return true;
}

static bool parse_u8(const char *text, uint8_t *out_value)
{
    uint32_t value = 0;
    if (!parse_u32(text, &value) || value > 0xFFU) return false;
    *out_value = (uint8_t)value;
    return true;
}

static const char *describe_si7021_error(esp_err_t err)
{
    switch (err) {
        case ESP_OK:
            return "OK";
        case ESP_ERR_INVALID_ARG:
            return "invalid parameter";
        case ESP_ERR_INVALID_STATE:
            return "sensor not configured";
        case ESP_ERR_NOT_FINISHED:
            return "measurement not ready";
        case ESP_ERR_INVALID_CRC:
            return "CRC check failed";
        case ESP_ERR_TIMEOUT:
            return "transfer timed out";
        case ESP_ERR_INVALID_RESPONSE:
            return "device did not acknowledge or returned an invalid response";
        default:
            return esp_err_to_name(err);
    }
}

static bool lock_sensor(void)
{
    return (s_lock != NULL) && (xSemaphoreTake(s_lock, portMAX_DELAY) == pdTRUE);
}

static void unlock_sensor(void)
{
    if (s_lock != NULL) {
        (void)xSemaphoreGive(s_lock);
    }
}

static esp_err_t ensure_ready_after_reset_locked(void)
{
    if (s_reset_ready_at_us == 0) return ESP_OK;
    if (esp_timer_get_time() < s_reset_ready_at_us) return ESP_ERR_NOT_FINISHED;
    s_reset_ready_at_us = 0;
    return ESP_OK;
}

static bool si7021_crc_ok(const uint8_t *data, size_t len, uint8_t expected_crc)
{
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++) {
            if ((crc & 0x80U) != 0U) {
                crc = (uint8_t)((crc << 1) ^ 0x31U);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc == expected_crc;
}

static float humidity_from_raw(uint16_t raw)
{
    raw &= 0xFFFCU;
    return ((125.0f * (float)raw) / 65536.0f) - 6.0f;
}

static float temperature_from_raw(uint16_t raw)
{
    raw &= 0xFFFCU;
    return ((175.72f * (float)raw) / 65536.0f) - 46.85f;
}

static esp_err_t si7021_write_locked(uint8_t value)
{
    return i2c_master_transmit(s_dev, &value, 1, SI7021_XFER_TIMEOUT_MS);
}

static esp_err_t si7021_read_locked(uint8_t *data, size_t len)
{
    return i2c_master_receive(s_dev, data, len, SI7021_XFER_TIMEOUT_MS);
}

static esp_err_t si7021_write_then_read_locked(const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_len)
{
    return i2c_master_transmit_receive(s_dev, tx, tx_len, rx, rx_len, SI7021_XFER_TIMEOUT_MS);
}

static esp_err_t si7021_read_measurement_locked(si7021_pending_t expected, float *out_value, uint16_t *out_raw)
{
    if (s_pending != expected) return ESP_ERR_INVALID_STATE;
    if (esp_timer_get_time() < s_ready_at_us) return ESP_ERR_NOT_FINISHED;

    uint8_t rx[3] = {0};
    esp_err_t err = si7021_read_locked(rx, sizeof(rx));
    if (err != ESP_OK) return err;
    if (!si7021_crc_ok(rx, 2, rx[2])) return ESP_ERR_INVALID_CRC;

    uint16_t raw = (uint16_t)(((uint16_t)rx[0] << 8) | rx[1]);
    if (out_raw != NULL) *out_raw = raw;
    if (out_value != NULL) {
        *out_value = (expected == SI7021_PENDING_HUMIDITY) ? humidity_from_raw(raw) : temperature_from_raw(raw);
    }

    s_pending = SI7021_PENDING_NONE;
    s_ready_at_us = 0;
    return ESP_OK;
}

static esp_err_t si7021_attach_device_locked(const esp_si7021_config_t *config)
{
    bool use_shared_bus = false;

    if (esp_i2c_master_is_configured()) {
        esp_i2c_master_config_t shared_cfg = {0};
        esp_err_t shared_err = esp_i2c_master_get_config(&shared_cfg);
        if (shared_err == ESP_OK &&
            shared_cfg.port_num == config->i2c_port &&
            shared_cfg.sda_gpio_num == config->sda_gpio_num &&
            shared_cfg.scl_gpio_num == config->scl_gpio_num &&
            shared_cfg.clock_hz == config->i2c_clock_hz) {
            shared_err = esp_i2c_master_get_bus_handle(&s_bus);
            if (shared_err == ESP_OK) {
                use_shared_bus = true;
                s_bus_owned = false;
            }
        }
    }

    if (!use_shared_bus) {
        i2c_master_bus_config_t bus_cfg = {
            .i2c_port = config->i2c_port,
            .sda_io_num = config->sda_gpio_num,
            .scl_io_num = config->scl_gpio_num,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = true,
        };
        esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
        if (err != ESP_OK) return err;
        s_bus_owned = true;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = config->i2c_address,
        .scl_speed_hz = config->i2c_clock_hz,
    };
    esp_err_t err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        if (s_bus_owned && s_bus != NULL) {
            (void)i2c_del_master_bus(s_bus);
        }
        s_bus = NULL;
        s_bus_owned = false;
        return err;
    }

    s_cfg = *config;
    s_configured = true;
    return ESP_OK;
}

static void si7021_release_locked(void)
{
    if (s_dev != NULL) {
        (void)i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
    }
    if (s_bus_owned && s_bus != NULL) {
        (void)i2c_del_master_bus(s_bus);
    }
    s_bus = NULL;
    s_bus_owned = false;
    s_configured = false;
    s_cfg = (esp_si7021_config_t){0};
    s_pending = SI7021_PENDING_NONE;
    s_ready_at_us = 0;
    s_reset_ready_at_us = 0;
}

esp_err_t esp_si7021_init(bool log_enabled, bool at_enabled)
{
    if (s_initialized) return ESP_ERR_INVALID_STATE;
    if (at_enabled && !esp_at_is_initialized()) return ESP_ERR_INVALID_STATE;

    s_lock = xSemaphoreCreateMutexStatic(&s_lock_buffer);
    if (s_lock == NULL) return ESP_ERR_NO_MEM;

    s_log_enabled = log_enabled;
    s_at_enabled = at_enabled;
    s_initialized = true;

    if (s_at_enabled) {
        esp_err_t err = register_at_commands();
        if (err != ESP_OK) {
            s_initialized = false;
            s_log_enabled = false;
            s_at_enabled = false;
            s_lock = NULL;
            return err;
        }
    }

    SI_LOGI("initialized (AT=%s)", s_at_enabled ? "on" : "off");
    return ESP_OK;
}

esp_err_t esp_si7021_deinit(void)
{
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    if (!lock_sensor()) return ESP_ERR_INVALID_STATE;

    unregister_at_commands();
    si7021_release_locked();
    s_initialized = false;
    s_log_enabled = false;
    s_at_enabled = false;
    unlock_sensor();
    s_lock = NULL;
    return ESP_OK;
}

bool esp_si7021_is_initialized(void)
{
    return s_initialized;
}

bool esp_si7021_is_configured(void)
{
    return s_initialized && s_configured && (s_dev != NULL);
}

esp_err_t esp_si7021_configure(const esp_si7021_config_t *config)
{
    if (!s_initialized || config == NULL) return ESP_ERR_INVALID_ARG;
    if (!lock_sensor()) return ESP_ERR_INVALID_STATE;

    si7021_release_locked();
    esp_err_t err = si7021_attach_device_locked(config);
    unlock_sensor();
    return err;
}

esp_err_t esp_si7021_configure_default(void)
{
    const esp_si7021_config_t config = {
        .i2c_port = SI7021_DEFAULT_I2C_PORT,
        .sda_gpio_num = SI7021_DEFAULT_SDA_GPIO,
        .scl_gpio_num = SI7021_DEFAULT_SCL_GPIO,
        .i2c_address = SI7021_DEFAULT_ADDR,
        .i2c_clock_hz = SI7021_DEFAULT_I2C_HZ,
    };
    return esp_si7021_configure(&config);
}

esp_err_t esp_si7021_soft_reset(void)
{
    if (!esp_si7021_is_configured()) return ESP_ERR_INVALID_STATE;
    if (!lock_sensor()) return ESP_ERR_INVALID_STATE;

    esp_err_t err = ensure_ready_after_reset_locked();
    if (err == ESP_OK) {
        err = si7021_write_locked(SI7021_CMD_SOFT_RESET);
        if (err == ESP_OK) {
            s_pending = SI7021_PENDING_NONE;
            s_ready_at_us = 0;
            s_reset_ready_at_us = esp_timer_get_time() + SI7021_RESET_TIME_US;
        }
    }
    unlock_sensor();
    return err;
}

esp_err_t esp_si7021_read_user_register(uint8_t *out_value)
{
    if (out_value == NULL) return ESP_ERR_INVALID_ARG;
    if (!esp_si7021_is_configured()) return ESP_ERR_INVALID_STATE;
    if (!lock_sensor()) return ESP_ERR_INVALID_STATE;

    uint8_t cmd = SI7021_CMD_READ_USER1;
    esp_err_t err = ensure_ready_after_reset_locked();
    if (err == ESP_OK) {
        err = si7021_write_then_read_locked(&cmd, 1, out_value, 1);
    }
    unlock_sensor();
    return err;
}

esp_err_t esp_si7021_write_user_register(uint8_t value)
{
    if (!esp_si7021_is_configured()) return ESP_ERR_INVALID_STATE;
    if (!lock_sensor()) return ESP_ERR_INVALID_STATE;

    uint8_t tx[2] = { SI7021_CMD_WRITE_USER1, value };
    esp_err_t err = ensure_ready_after_reset_locked();
    if (err == ESP_OK) {
        err = i2c_master_transmit(s_dev, tx, sizeof(tx), SI7021_XFER_TIMEOUT_MS);
    }
    unlock_sensor();
    return err;
}

esp_err_t esp_si7021_start_humidity_measurement(void)
{
    if (!esp_si7021_is_configured()) return ESP_ERR_INVALID_STATE;
    if (!lock_sensor()) return ESP_ERR_INVALID_STATE;

    esp_err_t err = ensure_ready_after_reset_locked();
    if (err == ESP_OK) {
        err = si7021_write_locked(SI7021_CMD_MEAS_RH_NOHOLD);
        if (err == ESP_OK) {
            s_pending = SI7021_PENDING_HUMIDITY;
            s_ready_at_us = esp_timer_get_time() + SI7021_RH_MAX_TIME_US;
        }
    }
    unlock_sensor();
    return err;
}

esp_err_t esp_si7021_start_temperature_measurement(void)
{
    if (!esp_si7021_is_configured()) return ESP_ERR_INVALID_STATE;
    if (!lock_sensor()) return ESP_ERR_INVALID_STATE;

    esp_err_t err = ensure_ready_after_reset_locked();
    if (err == ESP_OK) {
        err = si7021_write_locked(SI7021_CMD_MEAS_T_NOHOLD);
        if (err == ESP_OK) {
            s_pending = SI7021_PENDING_TEMPERATURE;
            s_ready_at_us = esp_timer_get_time() + SI7021_T_MAX_TIME_US;
        }
    }
    unlock_sensor();
    return err;
}

esp_err_t esp_si7021_read_humidity(float *out_rh_percent, uint16_t *out_raw)
{
    if (!esp_si7021_is_configured()) return ESP_ERR_INVALID_STATE;
    if (!lock_sensor()) return ESP_ERR_INVALID_STATE;
    esp_err_t err = ensure_ready_after_reset_locked();
    if (err == ESP_OK) {
        err = si7021_read_measurement_locked(SI7021_PENDING_HUMIDITY, out_rh_percent, out_raw);
    }
    unlock_sensor();
    return err;
}

esp_err_t esp_si7021_read_temperature_c(float *out_temp_c, uint16_t *out_raw)
{
    if (!esp_si7021_is_configured()) return ESP_ERR_INVALID_STATE;
    if (!lock_sensor()) return ESP_ERR_INVALID_STATE;
    esp_err_t err = ensure_ready_after_reset_locked();
    if (err == ESP_OK) {
        err = si7021_read_measurement_locked(SI7021_PENDING_TEMPERATURE, out_temp_c, out_raw);
    }
    unlock_sensor();
    return err;
}

esp_err_t esp_si7021_read_previous_temperature_c(float *out_temp_c, uint16_t *out_raw)
{
    if (!esp_si7021_is_configured()) return ESP_ERR_INVALID_STATE;
    if (!lock_sensor()) return ESP_ERR_INVALID_STATE;

    uint8_t tx = SI7021_CMD_READ_PREV_T;
    uint8_t rx[2] = {0};
    esp_err_t err = ensure_ready_after_reset_locked();
    if (err == ESP_OK) {
        err = si7021_write_then_read_locked(&tx, 1, rx, sizeof(rx));
        if (err == ESP_OK) {
            uint16_t raw = (uint16_t)(((uint16_t)rx[0] << 8) | rx[1]);
            if (out_raw != NULL) *out_raw = raw;
            if (out_temp_c != NULL) *out_temp_c = temperature_from_raw(raw);
        }
    }
    unlock_sensor();
    return err;
}

static esp_err_t register_at_commands(void)
{
    esp_err_t err = esp_at_register_cmd_example("AT+SI7021?", handle_at_si7021_query, "AT+SI7021?");
    if (err != ESP_OK) return err;
    err = esp_at_register_cmd_example("AT+SI7021", handle_at_si7021, "AT+SI7021=CFG");
    if (err != ESP_OK) {
        (void)esp_at_unregister_cmd("AT+SI7021?");
        return err;
    }
    err = esp_at_set_help_visible("AT+SI7021", false);
    if (err != ESP_OK) {
        (void)esp_at_unregister_cmd("AT+SI7021");
        (void)esp_at_unregister_cmd("AT+SI7021?");
        return err;
    }
    return ESP_OK;
}

static void unregister_at_commands(void)
{
    (void)esp_at_unregister_cmd("AT+SI7021?");
    (void)esp_at_unregister_cmd("AT+SI7021");
}

static void handle_at_si7021_query(const char *param)
{
    (void)param;
    AT(C "SI7021:");
    AT(C "  init     : %s", s_initialized ? "TRUE" : "FALSE");
    AT(C "  cfg      : %s", esp_si7021_is_configured() ? "TRUE" : "FALSE");
    AT(C "  i2c_port : %d", s_cfg.i2c_port);
    AT(C "  sda/scl  : %d / %d", s_cfg.sda_gpio_num, s_cfg.scl_gpio_num);
    AT(C "  addr     : 0x%02X", s_cfg.i2c_address);
    AT(C "  i2c_hz   : %lu", (unsigned long)s_cfg.i2c_clock_hz);
    AT(C "  pending  : %s",
       (s_pending == SI7021_PENDING_HUMIDITY) ? "HUMIDITY" :
       (s_pending == SI7021_PENDING_TEMPERATURE) ? "TEMPERATURE" : "NONE");
    AT(C "Usage:");
    AT(C "  AT+SI7021=CFG");
    AT(C "  AT+SI7021=CFG,<addr>[,<i2c_hz>]");
    AT(C "  AT+SI7021=RESET");
    AT(C "  AT+SI7021=USER?");
    AT(C "  AT+SI7021=USER,<value>");
    AT(C "  AT+SI7021=RH,START");
    AT(C "  AT+SI7021=RH,READ");
    AT(C "  AT+SI7021=TEMP,START");
    AT(C "  AT+SI7021=TEMP,READ");
    AT(C "  AT+SI7021=TEMP,PREV");
}

static void handle_at_si7021(const char *param)
{
    if (param == NULL || *param == '\0') {
        AT(R "ERROR: use AT+SI7021? for syntax");
        return;
    }

    char work[96];
    if (strlen(param) >= sizeof(work)) {
        AT(R "ERROR: command too long");
        return;
    }
    strncpy(work, param, sizeof(work) - 1U);
    work[sizeof(work) - 1U] = '\0';

    char *tokens[4] = {0};
    int token_count = 0;
    char *ctx = NULL;
    char *tok = strtok_r(work, ",", &ctx);
    while (tok != NULL && token_count < 4) {
        tokens[token_count++] = trim_ws(tok);
        tok = strtok_r(NULL, ",", &ctx);
    }

    if (token_count == 1 && ci_equals(tokens[0], "CFG")) {
        esp_err_t err = esp_si7021_configure_default();
        if (err != ESP_OK) {
            AT(R "ERROR: configuration failed: %s", describe_si7021_error(err));
            return;
        }
        AT(G "OK");
        return;
    }

    if (token_count >= 1 && ci_equals(tokens[0], "CFG")) {
        uint8_t addr = SI7021_DEFAULT_ADDR;
        uint32_t hz = SI7021_DEFAULT_I2C_HZ;
        if (token_count >= 2 && !parse_u8(tokens[1], &addr)) {
            AT(R "ERROR: invalid parameter");
            return;
        }
        if (token_count >= 3 && !parse_u32(tokens[2], &hz)) {
            AT(R "ERROR: invalid parameter");
            return;
        }
        esp_si7021_config_t config = {
            .i2c_port = SI7021_DEFAULT_I2C_PORT,
            .sda_gpio_num = SI7021_DEFAULT_SDA_GPIO,
            .scl_gpio_num = SI7021_DEFAULT_SCL_GPIO,
            .i2c_address = addr,
            .i2c_clock_hz = hz,
        };
        esp_err_t err = esp_si7021_configure(&config);
        if (err != ESP_OK) {
            AT(R "ERROR: configuration failed: %s", describe_si7021_error(err));
            return;
        }
        AT(G "OK");
        return;
    }

    if (token_count == 1 && ci_equals(tokens[0], "RESET")) {
        esp_err_t err = esp_si7021_soft_reset();
        if (err != ESP_OK) {
            AT(R "ERROR: reset failed: %s", describe_si7021_error(err));
            return;
        }
        AT(G "OK");
        return;
    }

    if (token_count == 1 && ci_equals(tokens[0], "USER?")) {
        uint8_t value = 0;
        esp_err_t err = esp_si7021_read_user_register(&value);
        if (err != ESP_OK) {
            AT(R "ERROR: user register read failed: %s", describe_si7021_error(err));
            return;
        }
        AT(C "User register: 0x%02X", value);
        return;
    }

    if (token_count == 2 && ci_equals(tokens[0], "USER")) {
        uint8_t value = 0;
        if (!parse_u8(tokens[1], &value)) {
            AT(R "ERROR: invalid parameter");
            return;
        }
        esp_err_t err = esp_si7021_write_user_register(value);
        if (err != ESP_OK) {
            AT(R "ERROR: user register write failed: %s", describe_si7021_error(err));
            return;
        }
        AT(G "OK");
        return;
    }

    if (token_count == 2 && ci_equals(tokens[0], "RH") && ci_equals(tokens[1], "START")) {
        esp_err_t err = esp_si7021_start_humidity_measurement();
        if (err != ESP_OK) {
            AT(R "ERROR: humidity start failed: %s", describe_si7021_error(err));
            return;
        }
        AT(G "OK");
        return;
    }

    if (token_count == 2 && ci_equals(tokens[0], "RH") && ci_equals(tokens[1], "READ")) {
        float rh = 0.0f;
        uint16_t raw = 0;
        esp_err_t err = esp_si7021_read_humidity(&rh, &raw);
        if (err != ESP_OK) {
            AT(R "ERROR: humidity read failed: %s", describe_si7021_error(err));
            return;
        }
        AT(C "Humidity: %.2f %%RH (raw=0x%04X)", (double)rh, raw);
        return;
    }

    if (token_count == 2 && ci_equals(tokens[0], "TEMP") && ci_equals(tokens[1], "START")) {
        esp_err_t err = esp_si7021_start_temperature_measurement();
        if (err != ESP_OK) {
            AT(R "ERROR: temperature start failed: %s", describe_si7021_error(err));
            return;
        }
        AT(G "OK");
        return;
    }

    if (token_count == 2 && ci_equals(tokens[0], "TEMP") && ci_equals(tokens[1], "READ")) {
        float temp_c = 0.0f;
        uint16_t raw = 0;
        esp_err_t err = esp_si7021_read_temperature_c(&temp_c, &raw);
        if (err != ESP_OK) {
            AT(R "ERROR: temperature read failed: %s", describe_si7021_error(err));
            return;
        }
        AT(C "Temperature: %.2f C (raw=0x%04X)", (double)temp_c, raw);
        return;
    }

    if (token_count == 2 && ci_equals(tokens[0], "TEMP") && ci_equals(tokens[1], "PREV")) {
        float temp_c = 0.0f;
        uint16_t raw = 0;
        esp_err_t err = esp_si7021_read_previous_temperature_c(&temp_c, &raw);
        if (err != ESP_OK) {
            AT(R "ERROR: previous temperature read failed: %s", describe_si7021_error(err));
            return;
        }
        AT(C "Previous temperature: %.2f C (raw=0x%04X)", (double)temp_c, raw);
        return;
    }

    AT(R "ERROR: use AT+SI7021? for syntax");
}
