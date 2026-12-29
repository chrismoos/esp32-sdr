/* SPDX-License-Identifier: Apache-2.0 */
#ifndef IQB_RATES_H_
#define IQB_RATES_H_

/* Everything on one board is a fixed ratio of its 40 MHz crystal. */
#define IQB_CPU_HZ         240000000U
#define IQB_DAC_HZ         40000000U
#define IQB_ADC_HZ         16000000U
#define IQB_TX_MID_HZ      1000000U
#define IQB_RX_MID_HZ      2000000U
#define IQB_CYCLES_PER_DAC 6U
#define IQB_CYCLES_PER_ADC 15U

#define IQB_SLOT_DAC    12500U
#define IQB_SLOT_CYCLES 75000U

#define IQB_FRAME_CYCLES 4800000U

/* Rates on the USB link in samples per second. Each divides both converter rates. */
#define IQB_WIRE_RATES     {500000U, 400000U, 320000U, 250000U, 125000U}
#define IQB_WIRE_RATE_MAX  500000U
#define IQB_WIRE_RATES_NUM 5U

_Static_assert(IQB_SLOT_DAC * IQB_CYCLES_PER_DAC == IQB_SLOT_CYCLES, "slot length");
_Static_assert(IQB_FRAME_CYCLES % IQB_SLOT_CYCLES == 0, "a frame is a whole number of slots");

#endif
