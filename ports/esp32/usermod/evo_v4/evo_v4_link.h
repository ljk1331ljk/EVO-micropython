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
    uint16_t _sequence = 0;
    uint32_t _version = 0;
};
