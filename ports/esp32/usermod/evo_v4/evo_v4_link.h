// SPI link to the RP2354B motor controller of the EvolutionX1E V4.0.
#pragma once
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/spi_master.h"
#include "evo_v4_protocol.h"

class EvoX1EV2
{
public:
    static constexpr int Sck = 41, Mosi = 39, Miso = 42, Cs = 40, Reset = 38, Ready = 48;

    /** Sets up the pins, restarts the motor controller and stops all motors. */
    bool begin();
    bool connected();
    /** Ports 1..6, duty -4095..4095, zero coasts. */
    bool motorPower(uint8_t port, int duty);
    /** Bit 0 selects M1. Returns all six counts from one snapshot. */
    bool motorBatch(uint8_t mask, const int32_t (&duties)[6], int32_t (&counts)[6]);
    bool motorCounts(int32_t (&counts)[6]);
    bool motorSlowDecay(bool on);
    bool stopAll();

    // Updating the controller's own firmware. See evo/firmware.py.
    bool confirmFirmware();
    bool updateBegin(uint32_t size, uint32_t crc);
    /** One page of 256 bytes, in order. */
    bool updatePage(uint32_t offset, const uint8_t *data);
    bool updateCommit();
    bool updateAbort();
    /** False while a new firmware is on trial. As of the last connected(). */
    bool confirmed() const {
        return _confirmed;
    }
    /** The flash slot in use, 0 or 1. As of the last connected(). */
    int slot() const {
        return _slot;
    }
    bool supportsMotorBatch() const {
        return _batchSupported;
    }
    bool supportsSlowDecay() const {
        return _slowDecaySupported;
    }
    uint32_t firmwareVersion() const {
        return _version;
    }

    volatile uint32_t _stops = 0; // stopAll() calls, seen by the motion controller

private:
    void transferFrame(const uint8_t *tx, uint8_t *rx);
    bool exchange(uint8_t command, uint32_t arg, const uint8_t *data, uint16_t size, uint8_t *reply = nullptr);
    bool waitReady(bool state, uint32_t timeout);
    spi_device_handle_t _device = nullptr;
    SemaphoreHandle_t _mutex = nullptr;
    bool _begun = false, _batchSupported = false, _slowDecaySupported = false;
    bool _confirmed = false;
    int _slot = 0;
    uint16_t _sequence = 0;
    uint32_t _version = 0;
};
