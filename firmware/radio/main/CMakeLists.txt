idf_component_register(SRCS "main.c" "tx.c" "rx.c" "frame_pulse.c" "pulse.c"
                       REQUIRES iqb iqb_usb esp32_radio esp_driver_gpio esp_driver_mcpwm esp_timer esp_app_format
                                esp_hw_support esp_hal_rmt esp_psram nvs_flash
                                esp_driver_tsens)
target_compile_options(${COMPONENT_LIB} PRIVATE $<$<COMPILE_LANGUAGE:C>:-Werror=frame-larger-than=2048>)
