/**
 * @file icm42688.cpp
 * @brief ICM-42688-P SPI driver implementation (ESP-IDF).
 */
#include "falco/sensor/icm42688.hpp"

#include <cstdio>

#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace falco::sensor {

namespace {

/** @brief Max bytes in one SPI transaction (command byte + data). */
constexpr size_t MAX_BURST = 16;

/** @brief Combine a high and low byte into a signed 16-bit value. */
int16_t combine(uint8_t high, uint8_t low) {
  return static_cast<int16_t>((high << 8) | low);
}

} // namespace

esp_err_t Icm42688::init() {
  spi_device_interface_config_t dev = {};
  dev.clock_speed_hz = clock_hz_;
  dev.mode = 0;
  dev.spics_io_num = cs_;
  dev.queue_size = 1;

  esp_err_t err = spi_bus_add_device(host_, &dev, &handle_);
  if (err != ESP_OK) {
    printf("spi_bus_add_device failed: %s\n", esp_err_to_name(err));
    return err;
  }

  uint8_t who = read_reg(REG_WHO_AM_I);
  if (who != WHO_AM_I_VALUE) {
    printf("ICM-42688-P not found — check wiring, CS pin, power\n");
    return ESP_ERR_NOT_FOUND;
  }

  write_reg(REG_GYRO_CONFIG0, 0x06);
  write_reg(REG_ACCEL_CONFIG0, 0x06);

  write_reg(REG_PWR_MGMT0, 0x0F);
  vTaskDelay(pdMS_TO_TICKS(50));

  uint8_t pwr = read_reg(REG_PWR_MGMT0);
  printf("PWR_MGMT0 = 0x%02X (expect 0x0F)\n", pwr);

  return ESP_OK;
}

uint8_t Icm42688::read_reg(uint8_t reg) {
  uint8_t tx[2] = {static_cast<uint8_t>(reg | 0x80), 0x00};
  uint8_t rx[2] = {};

  spi_transaction_t t = {};
  t.length = 2 * 8;
  t.tx_buffer = tx;
  t.rx_buffer = rx;

  esp_err_t err = spi_device_polling_transmit(handle_, &t);
  if (err != ESP_OK) {
    printf("read_reg(0x%02X) failed: %s\n", reg, esp_err_to_name(err));
    return 0;
  }
  return rx[1];
}

void Icm42688::write_reg(uint8_t reg, uint8_t value) {
  uint8_t tx[2] = {static_cast<uint8_t>(reg & 0x7F), value};

  spi_transaction_t t = {};
  t.length = 2 * 8;
  t.tx_buffer = tx;

  esp_err_t err = spi_device_polling_transmit(handle_, &t);
  if (err != ESP_OK) {
    printf("write_reg(0x%02X) failed: %s\n", reg, esp_err_to_name(err));
  }
}

void Icm42688::read_regs(uint8_t start, uint8_t *buf, size_t count) {
  if (count + 1 > MAX_BURST) {
    printf("read_regs: count %u too large (max %u)\n",
           static_cast<unsigned>(count), static_cast<unsigned>(MAX_BURST - 1));
    return;
  }

  uint8_t tx[MAX_BURST] = {};
  uint8_t rx[MAX_BURST] = {};
  tx[0] = static_cast<uint8_t>(start | 0x80);

  spi_transaction_t t = {};
  t.length = (count + 1) * 8;
  t.tx_buffer = tx;
  t.rx_buffer = rx;

  esp_err_t err = spi_device_polling_transmit(handle_, &t);
  if (err != ESP_OK) {
    printf("read_regs(0x%02X) failed: %s\n", start, esp_err_to_name(err));
    return;
  }

  for (size_t i = 0; i < count; i++) {
    buf[i] = rx[i + 1];
  }
}

void Icm42688::read_raw(int16_t raw[6]) {
  uint8_t bytes[12];
  read_regs(REG_ACCEL_DATA_X1, bytes, 12);

  for (size_t n = 0; n < 6; n++) {
    raw[n] = combine(bytes[2 * n], bytes[2 * n + 1]);
  }
}

void Icm42688::read(ImuSample &out) {
  int16_t raw[6];
  read_raw(raw);

  for (size_t i = 0; i < 3; i++) {
    out.accel[i] = raw[i] / ACCEL_LSB_PER_G * GRAVITY;
    out.gyro[i] = raw[i + 3] / GYRO_LSB_PER_DPS * DEG_TO_RAD - gyro_bias_[i];
  }
}

void Icm42688::calibrate_gyro(size_t samples) {
  float sum[3] = {};

  for (size_t n = 0; n < samples; n++) {
    int16_t raw[6];
    read_raw(raw);
    for (size_t i = 0; i < 3; i++) {
      sum[i] += raw[i + 3] / GYRO_LSB_PER_DPS * DEG_TO_RAD;
    }
    esp_rom_delay_us(1000);
  }

  for (size_t i = 0; i < 3; i++) {
    gyro_bias_[i] = sum[i] / static_cast<float>(samples);
  }

  printf("Gyro bias: %.4f %.4f %.4f rad/s\n", gyro_bias_[0], gyro_bias_[1],
         gyro_bias_[2]);
}

} // namespace falco::sensor
