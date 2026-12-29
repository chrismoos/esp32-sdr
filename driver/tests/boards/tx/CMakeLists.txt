# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.22)
set(EXTRA_COMPONENT_DIRS "../../../components" "../common")
set(SDKCONFIG_DEFAULTS "../../../components/esp32_radio/sdkconfig.radio;../sdkconfig.bench")
set(COMPONENTS main)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(radio_test_tx)
