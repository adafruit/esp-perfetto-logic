idf_component_register(
    SRCS "logic_capture.c"
    INCLUDE_DIRS "include"
    REQUIRES driver esp_driver_gpio esp_driver_parlio esp_mm
)
