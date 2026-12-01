idf_component_register(
    SRCS "main.cpp"
    INCLUDE_DIRS "."
    REQUIRES dsp_engine esp_driver_i2s esp_timer
)
