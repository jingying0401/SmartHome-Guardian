idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_gpio esp_driver_i2c esp_driver_ledc
             esp_adc freertos ssd1306 esp_timer esp_rom log
             nvs_flash esp_event esp_wifi esp_rainmaker
             rmaker_app_network rmaker_app_insights
)