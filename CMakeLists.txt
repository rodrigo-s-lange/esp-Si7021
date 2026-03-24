idf_component_register(
    SRCS "esp_si7021.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_at esp_driver_i2c esp_i2c_master esp_timer freertos
)
