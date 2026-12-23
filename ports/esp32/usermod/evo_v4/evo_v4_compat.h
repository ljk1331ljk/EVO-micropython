// The small part of Arduino and EvoMotor that the motion controller of the
// EVO-arduino library uses, so that the controller stays the same in both.
#pragma once
#include <algorithm>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_timer.h"

#include "evo_v4_link.h"

#ifndef PI
#define PI 3.14159265358979f
#endif
#define DEG_TO_RAD (PI / 180.0f)
#define RAD_TO_DEG (180.0f / PI)
#define constrain(x, low, high) ((x) < (low) ? (low) : ((x) > (high) ? (high) : (x)))
using std::min;

static inline uint32_t micros() {
    return (uint32_t)esp_timer_get_time();
}
static inline uint32_t millis() {
    return (uint32_t)(esp_timer_get_time() / 1000);
}
static inline void delay(uint32_t ms) {
    vTaskDelay(pdMS_TO_TICKS(ms) ? pdMS_TO_TICKS(ms) : 1);
}

// Same values as the motor types of _evo.
enum { EVOMotor300 = 9, EVOMotor100 = 10, EVOMotor200 = 11, EVOMotor250 = 12 };
enum MotorStop { COAST = 0, BRAKE = 1, HOLD = 2 };

/** One motor port of the motor controller. */
struct EvoMotor
{
    EvoX1EV2 *_board = nullptr;
    int _remotePort = 0;
    bool _motorFlip = false, _remoteEncoderFlip = false;
    int _motorType = 0, _countPerRevolution = 0;
    int getCountPerRevolution() const {
        return _countPerRevolution;
    }
    void pauseMotorTask() {
    }
};
