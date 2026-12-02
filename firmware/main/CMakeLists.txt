idf_component_register(
    SRCS "falcon.cpp"
    INCLUDE_DIRS "."
<<<<<<< Updated upstream
    REQUIRES esp_timer esp_adc log led_strip crc lora tmtc flight_logic libgnc mpu6050 bmp180 w25q64
=======
    REQUIRES esp_timer esp_adc log led_strip crc lora tmtc flight_logic mpu6050 bmp180 w25q64 gps
>>>>>>> Stashed changes
)