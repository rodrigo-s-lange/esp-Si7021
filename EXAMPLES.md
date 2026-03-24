# Examples

## API

```c
ESP_ERROR_CHECK(esp_si7021_init(true, false));
ESP_ERROR_CHECK(esp_si7021_configure_default());
ESP_ERROR_CHECK(esp_si7021_start_humidity_measurement());

float humidity = 0.0f;
uint16_t humidity_raw = 0;
esp_err_t err = esp_si7021_read_humidity(&humidity, &humidity_raw);
if (err == ESP_ERR_NOT_FINISHED) {
    // Try again later.
}
```

## AT

```text
AT+ESP=SI7021,ENABLE,FALSE,TRUE
AT+SI7021=RH,START
AT+SI7021=RH,READ
AT+SI7021=TEMP,START
AT+SI7021=TEMP,READ
AT+SI7021=USER?
```
