/* SPDX-License-Identifier: Apache-2.0 */
/* The first sample bank is at 0x3fcb0000, and its instruction bus alias is at 0x403a0000. */
ASSERT(_heap_low_start <= 0x3fcb0000, "esp32_radio: static data reaches the sample banks");
ASSERT(_iram_end <= 0x403a0000, "esp32_radio: code in internal RAM reaches the sample banks");
