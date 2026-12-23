// Measured motor constants of the EvolutionX1E V4.0 motion controller.
#pragma once
#include "evo_v4_compat.h"

/**
 * How much power one motor type needs with braking PWM (slow decay):
 * power (0..4095) = offset + perRpm * rpm + perAccel * (rpm per second)
 */
struct EvoMotorProfile
{
    float offset;   // power that overcomes friction
    float perRpm;   // extra power per rpm
    float perAccel; // extra power per rpm/s of acceleration
};

// Measured on the 10 V motor supply. To add a motor type, add a case here.
inline bool evoMotorProfile(int type, EvoMotorProfile &profile) {
    switch (type)
    {
        case EVOMotor300:
            profile = {220.0f, 15.8f, 1.25f};
            return true;
        case EVOMotor200:
            profile = {100.0f, 24.0f, 1.3f};
            return true;
        default:
            return false;
    }
}
