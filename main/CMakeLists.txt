idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES sump sump_io esp_driver_uart
)
