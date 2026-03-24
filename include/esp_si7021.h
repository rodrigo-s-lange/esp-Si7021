#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int i2c_port;
    int sda_gpio_num;
    int scl_gpio_num;
    uint8_t i2c_address;
    uint32_t i2c_clock_hz;
} esp_si7021_config_t;

esp_err_t esp_si7021_init(bool log_enabled, bool at_enabled);
esp_err_t esp_si7021_deinit(void);
bool esp_si7021_is_initialized(void);

esp_err_t esp_si7021_configure(const esp_si7021_config_t *config);
esp_err_t esp_si7021_configure_default(void);
bool esp_si7021_is_configured(void);

esp_err_t esp_si7021_soft_reset(void);
esp_err_t esp_si7021_read_user_register(uint8_t *out_value);
esp_err_t esp_si7021_write_user_register(uint8_t value);

esp_err_t esp_si7021_start_humidity_measurement(void);
esp_err_t esp_si7021_start_temperature_measurement(void);
esp_err_t esp_si7021_read_humidity(float *out_rh_percent, uint16_t *out_raw);
esp_err_t esp_si7021_read_temperature_c(float *out_temp_c, uint16_t *out_raw);
esp_err_t esp_si7021_read_previous_temperature_c(float *out_temp_c, uint16_t *out_raw);

#ifdef __cplusplus
}
#endif
