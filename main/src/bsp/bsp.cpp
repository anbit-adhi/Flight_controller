/**
 * @file bsp.cpp
 * @brief Board support implementation (ESP-IDF).
 */
#include "falco/bsp/bsp.hpp"

namespace falco::bsp {

esp_err_t init() {
  spi_bus_config_t bus = {};
  bus.mosi_io_num = SPI_MOSI;
  bus.miso_io_num = SPI_MISO;
  bus.sclk_io_num = SPI_SCLK;
  bus.quadwp_io_num = -1;
  bus.quadhd_io_num = -1;

  return spi_bus_initialize(SPI_HOST, &bus, SPI_DMA_DISABLED);
}

} // namespace falco::bsp
