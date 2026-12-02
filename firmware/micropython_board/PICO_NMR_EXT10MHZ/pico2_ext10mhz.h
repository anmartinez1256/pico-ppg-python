/*
 * pico2_ext10mhz.h - pico-sdk board header: Raspberry Pi Pico 2 with a 10 MHz CMOS clock driven into XIN
 * (the 12 MHz crystal X1 removed; XIN is X1 pad 1).  Everything else is the stock Pico 2 (boards/pico2.h).
 *
 * The SDK only has PLL settings for a 12 MHz crystal, so both PLLs are given here (VCO 750-1600 MHz, REFDIV 1):
 *   PLL_SYS: 10 MHz x 150 = 1500 MHz / 5 / 2 = 150 MHz  (machine.freq() can change it later, e.g. 200 MHz)
 *   PLL_USB: 10 MHz x 144 = 1440 MHz / 6 / 5 =  48 MHz  (USB)
 * The XOSC stays in its 1-15 MHz range; with a clock on XIN it just passes the signal through.
 */
#ifndef _BOARDS_PICO2_EXT10MHZ_H
#define _BOARDS_PICO2_EXT10MHZ_H

// the SDK's CMake reads these lines (pico-sdk 2.3.0 also follows the #include below; the repeat is harmless)
pico_board_cmake_set(PICO_PLATFORM, rp2350)
pico_board_cmake_set_default(PICO_FLASH_SIZE_BYTES, (4 * 1024 * 1024))
pico_board_cmake_set_default(PICO_RP2350_A2_SUPPORTED, 1)

#define XOSC_HZ                 10000000
#define PLL_SYS_REFDIV          1
#define PLL_SYS_VCO_FREQ_HZ     (1500 * 1000000)
#define PLL_SYS_POSTDIV1        5
#define PLL_SYS_POSTDIV2        2
#define PLL_USB_REFDIV          1
#define PLL_USB_VCO_FREQ_HZ     (1440 * 1000000)
#define PLL_USB_POSTDIV1        6
#define PLL_USB_POSTDIV2        5

#include "boards/pico2.h"

#endif
