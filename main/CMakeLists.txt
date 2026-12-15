idf_component_register(
    SRCS "src/main.cpp"
         "src/bsp/bsp.cpp"
         "src/sensor/icm42688.cpp"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_spi esp_driver_gpio)
