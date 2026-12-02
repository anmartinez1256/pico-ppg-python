# PICO NMR Pulse Programmer (rev2): Raspberry Pi Pico 2 whose XIN is driven by the lab's 10 MHz reference
# (the 12 MHz crystal removed).  Same as MicroPython's RPI_PICO2 board apart from the clock set-up, which lives in
# the board header pico2_ext10mhz.h next to this file.
list(APPEND PICO_BOARD_HEADER_DIRS ${MICROPY_BOARD_DIR})
set(PICO_BOARD "pico2_ext10mhz")

if(NOT DEFINED MICROPY_HW_FLASH_STORAGE_BYTES)
    set(MICROPY_HW_FLASH_STORAGE_BYTES 3145728)  # 4MB flash - 1MB firmware = 3MB filesystem
endif()
