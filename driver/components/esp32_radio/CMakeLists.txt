# SPDX-License-Identifier: Apache-2.0
idf_component_register(
    SRCS "src/plan.c" "src/radio.c" "src/rx.c" "src/rx_track.c" "src/tx.c" "src/tx_arm.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
    PRIV_REQUIRES esp_phy esp_hw_support esp_timer esp_rom esp_system freertos heap soc)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra)
target_linker_script(${COMPONENT_LIB} INTERFACE "sample_memory.ld")
