/**
 * @file icm42688.hpp
 * @brief Public interface of the ICM-42688-P SPI driver.
 */
#pragma once

#include <cstddef>
#include <cstdint>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"

namespace falco::sensor {

class Icm42688 {
public:
  /** @brief Store the wiring. Does not touch hardware — call init() for that.
   *  @param host     SPI bus the IMU is on (already initialised by the BSP).
   *  @param cs       GPIO used as this IMU's chip select.
   *  @param clock_hz SPI clock for this device, in Hz. */
  Icm42688(spi_host_device_t host, gpio_num_t cs, int clock_hz)
      : host_(host), cs_(cs), clock_hz_(clock_hz) {}

  /** @brief Add the IMU to the bus, check WHO_AM_I, power on accel + gyro.
   *  @return ESP_OK on success, an error code otherwise. */
  esp_err_t init();

  /** @brief Read the latest raw data in one burst.
   *  @param raw Filled as {ax, ay, az, gx, gy, gz} in raw counts. */
  void read_raw(int16_t raw[6]);

private:
  static constexpr uint8_t REG_ACCEL_DATA_X1 = 0x1F;
  static constexpr uint8_t REG_PWR_MGMT0 = 0x4E;
  static constexpr uint8_t REG_WHO_AM_I = 0x75;
  static constexpr uint8_t WHO_AM_I_VALUE = 0x47;

  const spi_host_device_t host_;
  const gpio_num_t cs_;
  const int clock_hz_;

  spi_device_handle_t handle_ = nullptr;

  /** @brief Read one register.
   *  @param reg Register address.
   *  @return The register's value. */
  uint8_t read_reg(uint8_t reg);

  /** @brief Write one register.
   *  @param reg   Register address.
   *  @param value Byte to store. */
  void write_reg(uint8_t reg, uint8_t value);

  /** @brief Read consecutive registers in one transaction.
   *  @param start First register address.
   *  @param buf   Receives the bytes.
   *  @param count Number of registers to read. */
  void read_regs(uint8_t start, uint8_t *buf, size_t count);
};

} // namespace falco::sensor
