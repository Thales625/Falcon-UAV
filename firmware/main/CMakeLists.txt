idf_component_register(
    SRCS "falcon.cpp"
    INCLUDE_DIRS "."
    REQUIRES esp_timer log led_strip esp_wifi esp_event esp_netif nvs_flash lwip tmtc flight_logic libgnc mpu6050 bmp180 w25q64
)