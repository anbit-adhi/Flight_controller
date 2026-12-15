/* *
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

/** @brief One IMU sample in SI units, sensor frame. */
struct ImuSample {
  float accel[3]; ///< m/s², {x, y, z}
  float gyro[3];  ///< rad/s, {x, y, z}
};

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

  /** @brief Read the latest sample, scaled to SI units.
   *  @param out Receives acceleration in m/s² and angular rate in rad/s. */
  void read(ImuSample &out);

  /** @brief Measure the gyro bias by averaging samples. The board must be
   * still.
   *  @param samples Number of samples to average (500 at 1 kHz ≈ 0.5 s). */
  void calibrate_gyro(size_t samples = 500);

private:
  static constexpr uint8_t REG_ACCEL_DATA_X1 = 0x1F;
  static constexpr uint8_t REG_PWR_MGMT0 = 0x4E;
  static constexpr uint8_t REG_WHO_AM_I = 0x75;
  static constexpr uint8_t WHO_AM_I_VALUE = 0x47;

  static constexpr uint8_t REG_GYRO_CONFIG0 = 0x4F;
  static constexpr uint8_t REG_ACCEL_CONFIG0 = 0x50;

  static constexpr float ACCEL_LSB_PER_G = 2048.0f;
  static constexpr float GYRO_LSB_PER_DPS = 16.4f;
  static constexpr float GRAVITY = 9.80665f;
  static constexpr float DEG_TO_RAD = 3.14159265f / 180.0f;

  const spi_host_device_t host_;
  const gpio_num_t cs_;
  const int clock_hz_;
  float gyro_bias_[3] = {};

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
