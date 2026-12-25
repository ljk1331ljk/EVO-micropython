#ifndef EVO_MOTORPAIR_H
#define EVO_MOTORPAIR_H

#include <stdint.h>
#include <stdbool.h>

#include "py/obj.h"
#include "evo_motor.h"

#define EVO_ACCEL_NONE      (0)
#define EVO_ACCEL_TRAPEZOID (1)
#define EVO_ACCEL_SCURVE    (2)

#ifndef EVO_PAIR_INTEGRAL_BUF_SIZE
#define EVO_PAIR_INTEGRAL_BUF_SIZE 20
#endif

typedef struct _evo_motorpair_obj_t {
    mp_obj_base_t base;

    evo_motor_obj_t *m1;
    evo_motor_obj_t *m2;
    mp_obj_t imu;
    mp_obj_t imuHeadingMethod[2];
    bool imuHeadingMethodLoaded;
    bool _useIMU;

    int startSpeed;
    int endSpeed;
    int accel;
    int decel;
    uint8_t accelerationProfile;

    int kpSync;
    int kiSync;
    int kdSync;

    float kpIMU;
    float kiIMU;
    float kdIMU;

    float kpTurnIMU;
    float kiTurnIMU;
    float kdTurnIMU;

    uint8_t stopBehavior;
    uint32_t stallTimeoutMs;
    bool stalled;
    int32_t runLastLeftPosition;
    int32_t runLastRightPosition;
    uint32_t runLastLeftUpdateMs;
    uint32_t runLastRightUpdateMs;
    bool busy;
    void *job; // the move started by start...()
    mp_obj_t jobError;
} evo_motorpair_obj_t;

extern const mp_obj_type_t evo_motorpair_type;

// Ends the background moves, at a soft reset.
void evo_motorpair_jobs_reset(void);

#endif // EVO_MOTORPAIR_H
