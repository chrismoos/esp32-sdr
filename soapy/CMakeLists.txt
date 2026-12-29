cmake_minimum_required(VERSION 3.16)
project(SoapyEsp32 CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

find_package(SoapySDR CONFIG REQUIRED)
find_package(Threads REQUIRED)
find_program(CARGO cargo REQUIRED)

add_compile_options(-Wall -Wextra)

if(DEFINED ENV{CARGO_TARGET_DIR})
    set(DEFAULT_TARGET_DIR "$ENV{CARGO_TARGET_DIR}")
else()
    set(DEFAULT_TARGET_DIR "${CMAKE_CURRENT_BINARY_DIR}/cargo")
endif()
set(ESP32_SDR_CARGO_TARGET_DIR "${DEFAULT_TARGET_DIR}" CACHE PATH
    "Cargo target directory for the Rust library")
set(RUST_LIB
    "${ESP32_SDR_CARGO_TARGET_DIR}/release/${CMAKE_STATIC_LIBRARY_PREFIX}esp32_sdr_soapy${CMAKE_STATIC_LIBRARY_SUFFIX}")

# Cargo tracks its own inputs, so it runs in every build and does nothing when it is current.
add_custom_target(esp32_sdr_rust ALL
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${ESP32_SDR_CARGO_TARGET_DIR}
            ${CARGO} build --release --locked -p esp32-sdr-soapy
            --manifest-path ${CMAKE_CURRENT_SOURCE_DIR}/../Cargo.toml
    BYPRODUCTS ${RUST_LIB}
    USES_TERMINAL
    COMMENT "Building the esp32-sdr-soapy Rust library")

add_library(esp32_sdr_rust_lib STATIC IMPORTED)
set_target_properties(esp32_sdr_rust_lib PROPERTIES IMPORTED_LOCATION ${RUST_LIB})
add_dependencies(esp32_sdr_rust_lib esp32_sdr_rust)

set(SYSTEM_LIBS Threads::Threads ${CMAKE_DL_LIBS})
if(APPLE)
    list(APPEND SYSTEM_LIBS "-framework CoreFoundation" "-framework IOKit")
else()
    list(APPEND SYSTEM_LIBS m rt)
endif()

SOAPY_SDR_MODULE_UTIL(
    TARGET esp32SoapySupport
    SOURCES
        module/Device.cpp
        module/Registration.cpp
    LIBRARIES esp32_sdr_rust_lib ${SYSTEM_LIBS})
target_include_directories(esp32SoapySupport PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
add_dependencies(esp32SoapySupport esp32_sdr_rust)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    # The symbols of the Rust runtime must not replace those of other modules in the process.
    target_link_options(esp32SoapySupport PRIVATE "-Wl,--exclude-libs,ALL")
endif()
