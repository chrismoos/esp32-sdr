# SPDX-License-Identifier: Apache-2.0
idf_component_register(SRCS "main.c" PRIV_REQUIRES esp32_radio common soc esp_hw_support)
# The tests read the PLL status and select transmit bus values, which are not part of the public interface.
idf_component_get_property(radio_dir esp32_radio COMPONENT_DIR)
target_include_directories(${COMPONENT_LIB} PRIVATE "${radio_dir}/src")
