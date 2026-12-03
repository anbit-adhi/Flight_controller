/**
 * @file bsp.hpp
 * @brief Board support: pin allocation and SPI bus setup.
 */
#pragma once

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"

namespace falco::bsp {

inline constexpr spi_host_device_t SPI_HOST = SPI2_HOST;
inline constexpr gpio_num_t SPI_SCLK = GPIO_NUM_12;
inline constexpr gpio_num_t SPI_MOSI = GPIO_NUM_5;
inline constexpr gpio_num_t SPI_MISO = GPIO_NUM_4;
inline constexpr gpio_num_t IMU_CS = GPIO_NUM_14;

/** @brief Initialise the SPI bus. Call once, before adding any device.
 *  @return ESP_OK on success, an error code otherwise. */
esp_err_t init();

} // namespace falco::bsp
