# SPDX-License-Identifier: Apache-2.0
idf_component_register(SRCS "bench.c" INCLUDE_DIRS "." REQUIRES esp_timer esp_system
    PRIV_REQUIRES esp_driver_usb_serial_jtag esp_hw_support)
