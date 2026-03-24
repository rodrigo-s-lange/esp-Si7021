# esp_si7021

Lightweight ESP-IDF component for the Silicon Labs `Si7021` temperature and humidity sensor.

## Goals

- no dynamic allocation
- no internal tasks
- thread-safe with a static mutex
- non-blocking measurement flow
- optional AT command interface
- can reuse `esp_i2c_master` when the shared bus is already configured

## Features

- component lifecycle: `init`, `deinit`, `is_initialized`
- default I2C configuration for `ESP32-C3` bring-up
- soft reset
- user register read/write
- non-blocking humidity measurement
- non-blocking temperature measurement
- previous-temperature read after humidity conversion
- CRC validation on no-hold measurement reads

## Default configuration

- I2C port: `0`
- SDA: `8`
- SCL: `9`
- address: `0x40`
- I2C clock: `400000`

## Typical flow

1. `esp_si7021_init(...)`
2. `esp_si7021_configure_default()`
3. `esp_si7021_start_humidity_measurement()`
4. retry `esp_si7021_read_humidity(...)` until it stops returning `ESP_ERR_NOT_FINISHED`

The same pattern applies to temperature conversion.

## Notes

- The component uses the no-hold commands so it does not block the task with conversion delays.
- If `esp_i2c_master` is already configured with matching `port`, `SDA`, `SCL`, and `clock`, this component reuses that bus instead of creating a second one.
