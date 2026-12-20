
#pragma once

#include "driver/gpio.h"
#include "driver/i2c.h"

// I2C configuration
#define I2C_PORT           I2C_NUM_0
#define I2C_SDA_GPIO       GPIO_NUM_4
#define I2C_SCL_GPIO       GPIO_NUM_5
#define I2C_HZ             100000
#define I2C_TIMEOUT_MS     200

// Onboard RGB LED (ESP32-S3-DevKitC-1)
#define ONBOARD_RGB_LED_GPIO GPIO_NUM_48
#define ONBOARD_RGB_LED_COUNT 1

// Device addresses
#define ADDR_OLED          0x3C
#define ADDR_OLED_ALT      0x3D
#define ADDR_RTC           0x68
#define ADDR_BME280        0x76
#define ADDR_BME280_ALT    0x77
