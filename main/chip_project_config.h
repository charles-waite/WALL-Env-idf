#pragma once

#include "sdkconfig.h"

// Existing build configurations can still carry the old shared test serial.
// Disable the SDK fallback even when reusing one of those configurations.
#undef CONFIG_USE_TEST_SERIAL_NUMBER
#define CONFIG_USE_TEST_SERIAL_NUMBER ""

#define CHIP_DEVICE_CONFIG_DEVICE_VENDOR_NAME "Waite Design Labs"
#define CHIP_DEVICE_CONFIG_DEVICE_PRODUCT_NAME "WALL-Env OLED Sensor"
#define CHIP_DEVICE_CONFIG_DEVICE_VENDOR_ID CONFIG_DEVICE_VENDOR_ID
#define CHIP_DEVICE_CONFIG_DEVICE_PRODUCT_ID CONFIG_DEVICE_PRODUCT_ID
#define CHIP_DEVICE_CONFIG_DEVICE_SOFTWARE_VERSION_STRING "1.6.1"
#define CHIP_DEVICE_CONFIG_DEFAULT_DEVICE_HARDWARE_VERSION_STRING "2.0"
