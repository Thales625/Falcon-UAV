idf_component_register(
    SRCS "joystick.c"
    INCLUDE_DIRS "."
    REQUIRES esp_timer driver esp_adc log
)
