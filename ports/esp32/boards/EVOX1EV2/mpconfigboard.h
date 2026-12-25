#ifndef MICROPY_HW_BOARD_NAME
// Can be set by mpconfigboard.cmake.
#define MICROPY_HW_BOARD_NAME               "EvoX1EV2"
#endif
#define MICROPY_HW_MCU_NAME                 "ESP32S3"

// Enable UART REPL for modules that have an external USB-UART and don't use native USB.
#define MICROPY_HW_ENABLE_UART_REPL         (1)

#define MICROPY_HW_I2C0_SCL                 (1)
#define MICROPY_HW_I2C0_SDA                 (2)

#define EVO_DEFAULT_NAME "Evo_X1EV2"
#define MICROPY_HW_USB_MANUFACTURER_STRING "TribalStudioz"
#define MICROPY_HW_USB_PRODUCT_FS_STRING EVO_DEFAULT_NAME
#define EVO_DEVICE_TYPE "EvoX1EV2"
#define EVO_CONTROLLER_TYPE "EvoX1EV2"
// Programs are kept in /programs/<name>/ and started from the menu.
#define EVO_MULTIPLE_PROGRAM_FILESYSTEM (true)
#define EVO_PROGRAM_MENU (1)
// Downloads over USB leave the program menu running.
#define MICROPY_HW_EVO_USB_LINK (1)
// What is printed also goes to a computer connected over Bluetooth.
#define MICROPY_HW_EVO_BLE_PRINT (1)
#define EVO_DEFAULT_BLE_DOWNLOAD_ENABLED (false)
#define EVO_DEFAULT_BLE_DOWNLOAD_ON_BOOT (false)

// Motors are driven by an RP2354B motor controller over SPI.
#define MICROPY_HW_EVO_RP2354 (1)
