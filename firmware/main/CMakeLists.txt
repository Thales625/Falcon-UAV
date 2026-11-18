idf_component_register(
    SRCS "falcon.cpp"
    INCLUDE_DIRS "."
    REQUIRES esp_timer esp_adc log led_strip crc lora tmtc flight_logic libgnc mpu6050 bmp180 w25q64
)