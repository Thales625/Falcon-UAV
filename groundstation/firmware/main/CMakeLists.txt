idf_component_register(
    SRCS "groundstation.cpp"
    INCLUDE_DIRS "."
    REQUIRES esp_timer driver tmtc lora
)
