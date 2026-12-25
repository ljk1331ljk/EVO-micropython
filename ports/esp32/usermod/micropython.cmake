# micropython/ports/esp32/usermod/EVOX1E/micropython.cmake

set(EVOX1E_DIR ${CMAKE_CURRENT_LIST_DIR})

set(EVOX1E_SOURCES
    ${EVOX1E_DIR}/mod_evo.c
    ${EVOX1E_DIR}/evo_pwm.c
    ${EVOX1E_DIR}/evo_motor.c
    ${EVOX1E_DIR}/evo_motorpair.c
    ${EVOX1E_DIR}/evo_linetrace.c
    ${EVOX1E_DIR}/evo_mecanum.c
    # Empty unless the board sets MICROPY_HW_EVO_USB_LINK.
    ${EVOX1E_DIR}/evo_usb_link.c
    # Empty unless the board sets MICROPY_HW_EVO_BLE_PRINT.
    ${EVOX1E_DIR}/evo_ble_print.c
    # EvoX1EV2. Empty unless the board sets MICROPY_HW_EVO_RP2354.
    ${EVOX1E_DIR}/evo_v4/mod_evo_v4.c
    ${EVOX1E_DIR}/evo_v4/evo_v4_api.cpp
    ${EVOX1E_DIR}/evo_v4/evo_v4_link.cpp
    ${EVOX1E_DIR}/evo_v4/evo_v4_motion.cpp
)

set(EVOX1E_INCLUDES
    ${EVOX1E_DIR}
    ${EVOX1E_DIR}/evo_v4
)

list(APPEND MICROPY_SOURCE_LIB ${EVOX1E_SOURCES})
include_directories(${EVOX1E_INCLUDES})

if(DEFINED ENV{EVO_VERSION})
    list(APPEND MICROPY_DEF_BOARD EVO_VERSION="$ENV{EVO_VERSION}")
endif()
