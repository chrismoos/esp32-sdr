set(dsp "${CMAKE_CURRENT_LIST_DIR}/../../../dsp")
file(GLOB sources "${dsp}/src/*.c" "${dsp}/pie/*.S")
idf_component_register(SRCS ${sources} INCLUDE_DIRS "${dsp}/include" PRIV_REQUIRES esp_common esp_rom)
target_compile_options(${COMPONENT_LIB} PRIVATE $<$<COMPILE_LANGUAGE:C>:-O2>
                       $<$<COMPILE_LANGUAGE:C>:-Werror=frame-larger-than=2048>)
