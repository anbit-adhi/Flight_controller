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

  while (true) {
    int16_t raw[6];
    imu.read_raw(raw);

    printf("acc %6d %6d %6d | gyro %6d %6d %6d\n", raw[0], raw[1], raw[2],
           raw[3], raw[4], raw[5]);

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}
