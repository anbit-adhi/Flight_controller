/**
 * @file main.cpp
 * @brief Application entry point: prints raw IMU samples.
 */
#include <cstdint>
#include <cstdio>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "falco/bsp/bsp.hpp"
#include "falco/sensor/icm42688.hpp"

namespace bsp = falco::bsp;

/** @brief Initialise the board and IMU, then print raw samples forever. */
extern "C" void app_main() {
  ESP_ERROR_CHECK(bsp::init());

  falco::sensor::Icm42688 imu(bsp::SPI_HOST, bsp::IMU_CS, 1'000'000);
  ESP_ERROR_CHECK(imu.init());
  printf("Calibrating gyro, keep still...\n");
  imu.calibrate_gyro();

  while (true) {
    falco::sensor::ImuSample s;
    imu.read(s);
    printf("acc %7.3f %7.3f %7.3f m/s2 | gyro %7.3f %7.3f %7.3f rad/s\n",
           s.accel[0], s.accel[1], s.accel[2], s.gyro[0], s.gyro[1], s.gyro[2]);
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}
