#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "esp_timer.h"
#include "py/runtime.h"
#include "py/mphal.h"
#include "evo_motorpair.h"

#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif
#ifndef MAX
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif

#define EVO_PAIR_LOOP_MS (1)
#define EVO_IMU_SAMPLE_MS (10)
#ifndef EVO_ACCEL_NONE
#define EVO_ACCEL_NONE      (0)
#endif
#ifndef EVO_ACCEL_TRAPEZOID
#define EVO_ACCEL_TRAPEZOID (1)
#endif
#ifndef EVO_ACCEL_SCURVE
#define EVO_ACCEL_SCURVE    (2)
#endif

static inline int clamp_i(int v, int lo, int hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static inline int abs_i(int v) {
    return v < 0 ? -v : v;
}

static inline int obj_get_rounded_int(mp_obj_t obj) {
    return (int)roundf((float)mp_obj_get_float(obj));
}

static inline int motor_angle_int(evo_motor_obj_t *m) {
    return (int)evo_motor_get_angle_deg(m);
}

static inline float clamp_f(float v, float lo, float hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static inline float smoothstep_f(float x) {
    x = clamp_f(x, 0.0f, 1.0f);
    return x * x * (3.0f - 2.0f * x);
}

static inline int lerp_i(int a, int b, float t) {
    t = clamp_f(t, 0.0f, 1.0f);
    return (int)((float)a + ((float)(b - a) * t) + 0.5f);
}

static inline int normalize_stop_behavior_int(int stop) {
    if (stop != EVO_STOP_COAST &&
        stop != EVO_STOP_BRAKE &&
        stop != EVO_STOP_HOLD) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid stop behavior"));
    }
    return stop;
}

static inline int normalize_stop_behavior_obj(mp_obj_t obj) {
    return normalize_stop_behavior_int(mp_obj_get_int(obj));
}

static evo_motor_obj_t *get_native_motor(mp_obj_t obj) {
    if (!mp_obj_is_type(obj, &evo_motor_type)) {
        mp_raise_TypeError(MP_ERROR_TEXT("expected native EvoMotor"));
    }
    return (evo_motor_obj_t *)MP_OBJ_TO_PTR(obj);
}

static int normalize_acceleration_profile(mp_obj_t obj) {
    int profile = mp_obj_get_int(obj);

    if (profile != EVO_ACCEL_NONE &&
        profile != EVO_ACCEL_TRAPEZOID &&
        profile != EVO_ACCEL_SCURVE) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid acceleration profile"));
    }

    return profile;
}

static void pair_apply_stop_now(evo_motorpair_obj_t *self, int stop) {
    if (stop == EVO_STOP_HOLD) {
        evo_motor_hold_c(self->m1);
        evo_motor_hold_c(self->m2);
    } else if (stop == EVO_STOP_BRAKE) {
        evo_motor_brake_c(self->m1);
        evo_motor_brake_c(self->m2);
    } else {
        evo_motor_coast_c(self->m1);
        evo_motor_coast_c(self->m2);
    }
}


typedef struct {
    int leftSpeed;
    int rightSpeed;
    int stopBehavior;

    int leftDir;
    int rightDir;
    int maxSpeed;
    float leftPowerRatio;
    float rightPowerRatio;
    float leftPowerRatioInv;
    float rightPowerRatioInv;

    int encPError;
    int integralError[EVO_PAIR_INTEGRAL_BUF_SIZE];
    int integralIndex;
    int integralSum;

    int speed;
    int enc;
    int encError;
    int lSpeed;
    int rSpeed;

    int degrees;
    int accel;
    int decel;
    int accelDist;
    int decelDist;
    int startSpeed;
    int endSpeed;

    int timems;
    int slowdowntime;
    int accelTimeMs;
    uint32_t t0_ms;
    int32_t lastLeftPosition;
    int32_t lastRightPosition;
    uint32_t lastLeftUpdateMs;
    uint32_t lastRightUpdateMs;
    bool imuStraight;
    bool imuRelative;
    float imuTargetHeading;
    float imuPError;
    float imuIntegral;
    uint32_t imuPrevMs;
    bool imuHasPrevious;
    int imuCorrection;
} evo_pair_exec_t;

static void pair_job_cancel(evo_motorpair_obj_t *self);

static float pair_get_imu_raw_heading(evo_motorpair_obj_t *self) {
    if (!self->imuHeadingMethodLoaded) {
        mp_load_method(self->imu, MP_QSTR_getEulerX, self->imuHeadingMethod);
        self->imuHeadingMethodLoaded = true;
    }
    return (float)mp_obj_get_float(
        mp_call_method_n_kw(0, 0, self->imuHeadingMethod)
        );
}

// Return the shortest signed angular displacement from target to heading.
// This works for negative angles and angles beyond 360 degrees, and prevents
// the 359 -> 0 sensor wrap from appearing as a 359-degree error.
static float pair_heading_error(float heading, float target) {
    float error = fmodf(heading - target, 360.0f);
    if (error >= 180.0f) {
        error -= 360.0f;
    } else if (error < -180.0f) {
        error += 360.0f;
    }
    return error;
}

static void pair_clear_stall(evo_motorpair_obj_t *self) {
    self->stalled = false;
    self->runLastLeftPosition = self->m1->position;
    self->runLastRightPosition = self->m2->position;
    self->runLastLeftUpdateMs = mp_hal_ticks_ms();
    self->runLastRightUpdateMs = self->runLastLeftUpdateMs;
}

static void pair_prepare_common(evo_motorpair_obj_t *self, evo_pair_exec_t *st) {
    pair_clear_stall(self);
    st->leftDir = (st->leftSpeed == 0) ? 0 : (st->leftSpeed > 0 ? 1 : -1);
    st->rightDir = (st->rightSpeed == 0) ? 0 : (st->rightSpeed > 0 ? 1 : -1);
    st->maxSpeed = MAX(st->leftSpeed * st->leftDir, st->rightSpeed * st->rightDir);

    if (abs_i(st->leftSpeed) == abs_i(st->rightSpeed)) {
        st->leftPowerRatio = 1.0f;
        st->rightPowerRatio = 1.0f;
    } else if (st->leftSpeed != 0 && st->rightSpeed != 0) {
        if (abs_i(st->leftSpeed) > abs_i(st->rightSpeed)) {
            st->leftPowerRatio = 1.0f;
            st->rightPowerRatio = fabsf((float)st->rightSpeed / (float)st->leftSpeed);
        } else {
            st->rightPowerRatio = 1.0f;
            st->leftPowerRatio = fabsf((float)st->leftSpeed / (float)st->rightSpeed);
        }
    } else {
        st->leftPowerRatio = (st->leftSpeed == 0) ? 0.0f : 1.0f;
        st->rightPowerRatio = (st->rightSpeed == 0) ? 0.0f : 1.0f;
    }

    st->leftPowerRatioInv = (st->leftPowerRatio == 0.0f) ? 0.0f : (1.0f / st->leftPowerRatio);
    st->rightPowerRatioInv = (st->rightPowerRatio == 0.0f) ? 0.0f : (1.0f / st->rightPowerRatio);

    st->encPError = 0;
    memset(st->integralError, 0, sizeof(st->integralError));
    st->integralIndex = 0;
    st->integralSum = 0;
    st->enc = 0;
    st->encError = 0;
    st->lSpeed = 0;
    st->rSpeed = 0;
    st->accelTimeMs = 0;
    st->imuPError = 0.0f;
    st->imuIntegral = 0.0f;
    st->imuPrevMs = 0;
    st->imuHasPrevious = false;
    st->imuCorrection = 0;

    st->lastLeftPosition = self->m1->position;
    st->lastRightPosition = self->m2->position;
    st->lastLeftUpdateMs = mp_hal_ticks_ms();
    st->lastRightUpdateMs = st->lastLeftUpdateMs;
}

// Track raw counts: even movement smaller than one degree resets the timer.
// Each commanded wheel has its own timer so the other wheel cannot mask a stall.
static bool pair_is_stalled(evo_motorpair_obj_t *self, evo_pair_exec_t *st) {
    uint32_t now = mp_hal_ticks_ms();
    int32_t left = self->m1->position;
    int32_t right = self->m2->position;
    if (left != st->lastLeftPosition || st->leftSpeed == 0) {
        st->lastLeftUpdateMs = now;
    }
    if (right != st->lastRightPosition || st->rightSpeed == 0) {
        st->lastRightUpdateMs = now;
    }
    st->lastLeftPosition = left;
    st->lastRightPosition = right;
    bool stalled = self->stallTimeoutMs != 0
        && ((st->leftSpeed != 0
            && (uint32_t)(now - st->lastLeftUpdateMs) >= self->stallTimeoutMs)
            || (st->rightSpeed != 0
                && (uint32_t)(now - st->lastRightUpdateMs) >= self->stallTimeoutMs));
    if (stalled) {
        self->stalled = true;
    }
    return stalled;
}

// Immediate commands retain their encoder history between calls. They only
// latch the status; the caller decides when to stop and clear the next run.
static void pair_check_run_stall(evo_motorpair_obj_t *self, int left, int right) {
    evo_pair_exec_t st = {
        .leftSpeed = left,
        .rightSpeed = right,
        .lastLeftPosition = self->runLastLeftPosition,
        .lastRightPosition = self->runLastRightPosition,
        .lastLeftUpdateMs = self->runLastLeftUpdateMs,
        .lastRightUpdateMs = self->runLastRightUpdateMs,
    };
    pair_is_stalled(self, &st);
    self->runLastLeftPosition = st.lastLeftPosition;
    self->runLastRightPosition = st.lastRightPosition;
    self->runLastLeftUpdateMs = st.lastLeftUpdateMs;
    self->runLastRightUpdateMs = st.lastRightUpdateMs;
}

static int pair_calc_degrees_profile_speed(evo_motorpair_obj_t *self, evo_pair_exec_t *st, int progress) {
    if (st->maxSpeed <= 0) {
        return 0;
    }

    if (self->accelerationProfile == EVO_ACCEL_NONE || st->degrees <= 0) {
        return st->maxSpeed;
    }

    progress = clamp_i(progress, 0, st->degrees);

    if (progress < (st->degrees - st->decelDist)) {
        if (st->accelDist <= 0 || progress >= st->accelDist || st->accel <= 0) {
            return st->maxSpeed;
        }

        if (self->accelerationProfile == EVO_ACCEL_SCURVE) {
            float t = smoothstep_f((float)progress / (float)st->accelDist);
            return clamp_i(lerp_i(st->startSpeed, st->maxSpeed, t), st->startSpeed, st->maxSpeed);
        }

        return clamp_i(
            st->startSpeed + ((st->maxSpeed - st->startSpeed) * progress) / st->accelDist,
            st->startSpeed,
            st->maxSpeed
            );
    }

    if (st->decelDist <= 0 || st->decel <= 0) {
        return st->endSpeed;
    }

    int decelProgress = progress - (st->degrees - st->decelDist);
    decelProgress = clamp_i(decelProgress, 0, st->decelDist);

    if (self->accelerationProfile == EVO_ACCEL_SCURVE) {
        float t = smoothstep_f((float)decelProgress / (float)st->decelDist);
        return clamp_i(lerp_i(st->maxSpeed, st->endSpeed, t), st->endSpeed, st->maxSpeed);
    }

    return clamp_i(
        st->maxSpeed - ((st->maxSpeed - st->endSpeed) * decelProgress) / st->decelDist,
        st->endSpeed,
        st->maxSpeed
        );
}

static int pair_calc_time_profile_speed(evo_motorpair_obj_t *self, evo_pair_exec_t *st, int elapsed) {
    if (st->maxSpeed <= 0) {
        return 0;
    }

    if (self->accelerationProfile == EVO_ACCEL_NONE) {
        return st->maxSpeed;
    }

    elapsed = clamp_i(elapsed, 0, st->timems);

    if (st->accelTimeMs > 0 && elapsed < st->accelTimeMs) {
        float t = (float)elapsed / (float)st->accelTimeMs;
        if (self->accelerationProfile == EVO_ACCEL_SCURVE) {
            t = smoothstep_f(t);
        }
        return clamp_i(lerp_i(st->startSpeed, st->maxSpeed, t), st->startSpeed, st->maxSpeed);
    }

    int decelStart = st->timems - st->slowdowntime;
    if (st->slowdowntime > 0 && elapsed >= decelStart) {
        float t = (float)(elapsed - decelStart) / (float)st->slowdowntime;
        if (self->accelerationProfile == EVO_ACCEL_SCURVE) {
            t = smoothstep_f(t);
        }
        return clamp_i(lerp_i(st->maxSpeed, st->endSpeed, t), st->endSpeed, st->maxSpeed);
    }

    return st->maxSpeed;
}

static void pair_apply_speed_and_sync(evo_motorpair_obj_t *self, evo_pair_exec_t *st) {
    if (st->leftSpeed != 0 && st->rightSpeed != 0) {
        int sync;
        if (st->imuStraight) {
            uint32_t now = mp_hal_ticks_ms();
            if (!st->imuHasPrevious
                || (uint32_t)(now - st->imuPrevMs) >= EVO_IMU_SAMPLE_MS) {
                float heading = pair_get_imu_raw_heading(self);
                float error = pair_heading_error(heading, st->imuTargetHeading);
                float derivative = 0.0f;

                if (st->imuHasPrevious) {
                    uint32_t dt = now - st->imuPrevMs;
                    if (dt > 0) {
                        derivative = (error - st->imuPError) * 1000.0f / (float)dt;

                        float candidateIntegral = st->imuIntegral
                            + error * ((float)dt / 1000.0f);
                        float candidateOutput = error * self->kpIMU
                            + candidateIntegral * self->kiIMU
                            + derivative * self->kdIMU;

                        // Conditional integration prevents the integral term
                        // from winding up while output is saturated.
                        if (candidateOutput >= -(float)EVO_PWM_MAX
                            && candidateOutput <= (float)EVO_PWM_MAX) {
                            st->imuIntegral = candidateIntegral;
                        }
                    }
                }

                float output = error * self->kpIMU
                    + st->imuIntegral * self->kiIMU
                    + derivative * self->kdIMU;
                st->imuCorrection = clamp_i(
                    (int)roundf(output),
                    -EVO_PWM_MAX,
                    EVO_PWM_MAX
                    );
                st->imuPError = error;
                st->imuPrevMs = now;
                st->imuHasPrevious = true;
            }
            sync = st->imuCorrection;
        } else {
            sync = st->encError * self->kpSync
                + (st->encError - st->encPError) * self->kdSync
                + st->integralSum * self->kiSync;
        }

        st->lSpeed = (int)((st->speed * st->leftPowerRatio) - sync) * st->leftDir;
        st->rSpeed = (int)((st->speed * st->rightPowerRatio) + sync) * st->rightDir;
    } else if (st->leftSpeed == 0) {
        st->lSpeed = 0;
        st->rSpeed = (int)(st->speed * st->rightPowerRatio) * st->rightDir;
    } else {
        st->rSpeed = 0;
        st->lSpeed = (int)(st->speed * st->leftPowerRatio) * st->leftDir;
    }

    evo_motor_run_power_c(self->m1, st->lSpeed);
    evo_motor_run_power_c(self->m2, st->rSpeed);
}

static void pair_update_encoder_state(evo_motorpair_obj_t *self, evo_pair_exec_t *st) {
    int a1 = motor_angle_int(self->m1);
    int a2 = motor_angle_int(self->m2);

    int leftEnc = (st->leftPowerRatioInv == 0.0f) ? 0 : (int)((float)a1 * st->leftPowerRatioInv) * st->leftDir;
    int rightEnc = (st->rightPowerRatioInv == 0.0f) ? 0 : (int)((float)a2 * st->rightPowerRatioInv) * st->rightDir;

    if (leftEnc < 0) {
        leftEnc = -leftEnc;
    }
    if (rightEnc < 0) {
        rightEnc = -rightEnc;
    }

    if (st->leftSpeed != 0 && st->rightSpeed != 0) {
        st->enc = (leftEnc + rightEnc) / 2;
        st->encError = leftEnc - rightEnc;
    } else if (st->leftSpeed == 0) {
        st->enc = rightEnc;
        st->encError = 0;
    } else {
        st->enc = leftEnc;
        st->encError = 0;
    }

    int evictionIndex = st->integralIndex;
    st->integralSum += st->encError - st->integralError[evictionIndex];
    st->integralError[evictionIndex] = st->encError;
}

static void pair_init_move_degrees(evo_motorpair_obj_t *self, evo_pair_exec_t *st) {
    evo_motor_reset_angle(self->m1);
    evo_motor_reset_angle(self->m2);

    self->m1->speed_integral = 0;
    self->m1->speed_last_error = 0;
    self->m1->speed_last_ms = 0;
    self->m2->speed_integral = 0;
    self->m2->speed_last_error = 0;
    self->m2->speed_last_ms = 0;

    pair_prepare_common(self, st);

    if (st->imuStraight) {
        st->imuTargetHeading = st->imuRelative
            ? pair_get_imu_raw_heading(self)
            : 0.0f;
    }

    st->startSpeed = MIN(self->startSpeed, st->maxSpeed);
    st->endSpeed = MIN(self->endSpeed, st->maxSpeed);

    if (self->accelerationProfile == EVO_ACCEL_NONE) {
        st->accel = 0;
        st->decel = 0;
        st->accelDist = 0;
        st->decelDist = 0;
        st->startSpeed = st->maxSpeed;
        st->endSpeed = st->maxSpeed;
    } else {
        st->accel = (st->leftSpeed == 0 || st->rightSpeed == 0) ? (self->accel * 2) : self->accel;
        st->decel = (st->leftSpeed == 0 || st->rightSpeed == 0) ? (self->decel * 2) : self->decel;

        if (st->accel <= 0 || st->maxSpeed <= st->startSpeed) {
            st->accel = 0;
            st->accelDist = 0;
            st->startSpeed = st->maxSpeed;
        } else {
            st->accelDist = (st->maxSpeed * st->maxSpeed - st->startSpeed * st->startSpeed) / 2 / st->accel;
        }

        if (st->decel <= 0 || st->maxSpeed <= st->endSpeed) {
            st->decel = 0;
            st->decelDist = 0;
            st->endSpeed = st->maxSpeed;
        } else {
            st->decelDist = (st->maxSpeed * st->maxSpeed - st->endSpeed * st->endSpeed) / 2 / st->decel;
        }

        if (st->accelDist + st->decelDist > st->degrees && (st->accel + st->decel) > 0) {
            st->decelDist = ((st->startSpeed * st->startSpeed - st->endSpeed * st->endSpeed) / 2 + st->accel * st->degrees) / (st->accel + st->decel);
            st->decelDist = clamp_i(st->decelDist, 0, st->degrees);
            st->accelDist = st->degrees - st->decelDist;
            st->maxSpeed = (int)sqrtf((float)(st->startSpeed * st->startSpeed + 2 * st->accel * st->accelDist));
        }
    }

    st->speed = st->startSpeed;
    pair_update_encoder_state(self, st);
}

static bool pair_step_move_degrees(evo_motorpair_obj_t *self, evo_pair_exec_t *st) {
    pair_update_encoder_state(self, st);

    if (pair_is_stalled(self, st) || st->enc >= st->degrees) {
        pair_apply_stop_now(self, st->stopBehavior);
        return true;
    }

    st->speed = pair_calc_degrees_profile_speed(self, st, st->enc);
    pair_apply_speed_and_sync(self, st);

    st->integralIndex++;
    if (st->integralIndex >= EVO_PAIR_INTEGRAL_BUF_SIZE) {
        st->integralIndex = 0;
    }
    st->encPError = st->encError;
    return false;
}

// A move that is stepped one loop at a time. The blocking functions run it to the
// end; the start...() methods leave the stepping to the caller through step().
enum {
    EVO_PAIR_JOB_NONE = 0,
    EVO_PAIR_JOB_DEGREES,
    EVO_PAIR_JOB_TIME,
    EVO_PAIR_JOB_TURN_ENCODER,
    EVO_PAIR_JOB_TURN_IMU,
};

typedef struct {
    evo_pair_exec_t st;
    uint8_t kind;
    // Turns only.
    int maxPower;
    int requestedDirection;
    int turnDegrees;
    int correctionTimeMs;
    float angle;
    float lastHeading;
    float turnedAngle;
    float previousError;
    float error;
    float turnIntegral;
    float pidOutput;
    uint32_t previousMs;
    uint32_t correctionStartMs;
    bool hasPrevious;
    bool correcting;
} evo_pair_job_t;

static bool pair_step_job(evo_motorpair_obj_t *self, evo_pair_job_t *job);

static void pair_run_job(evo_motorpair_obj_t *self, evo_pair_job_t *job) {
    while (1) {
        MICROPY_EVENT_POLL_HOOK;
        if (pair_step_job(self, job)) {
            break;
        }
        mp_hal_delay_ms(EVO_PAIR_LOOP_MS);
    }
    self->busy = false;
}

static void pair_begin_degrees(evo_motorpair_obj_t *self, evo_pair_job_t *job,
    int leftSpeed,
    int rightSpeed,
    int degrees,
    int stopBehavior,
    bool imuStraight,
    bool imuRelative) {
    evo_pair_exec_t *st = &job->st;
    job->kind = EVO_PAIR_JOB_DEGREES;
    st->leftSpeed = leftSpeed;
    st->rightSpeed = rightSpeed;
    st->degrees = abs_i(degrees);
    st->stopBehavior = stopBehavior;
    st->imuStraight = imuStraight;
    st->imuRelative = imuRelative;

    self->busy = true;
    pair_init_move_degrees(self, st);
}

static void pair_run_move_degrees(evo_motorpair_obj_t *self,
    int leftSpeed,
    int rightSpeed,
    int degrees,
    int stopBehavior) {
    evo_pair_job_t job;
    pair_begin_degrees(self, &job, leftSpeed, rightSpeed, degrees, stopBehavior, false, false);
    pair_run_job(self, &job);
}

static void pair_init_move_time(evo_motorpair_obj_t *self, evo_pair_exec_t *st) {
    evo_motor_reset_angle(self->m1);
    evo_motor_reset_angle(self->m2);

    self->m1->speed_integral = 0;
    self->m1->speed_last_error = 0;
    self->m1->speed_last_ms = 0;
    self->m2->speed_integral = 0;
    self->m2->speed_last_error = 0;
    self->m2->speed_last_ms = 0;

    pair_prepare_common(self, st);

    st->startSpeed = MIN(self->startSpeed, st->maxSpeed);
    st->endSpeed = MIN(self->endSpeed, st->maxSpeed);

    st->accel = (st->leftSpeed == 0 || st->rightSpeed == 0) ? (self->accel * 2) : self->accel;
    st->decel = (st->leftSpeed == 0 || st->rightSpeed == 0) ? (self->decel * 2) : self->decel;

    if (self->accelerationProfile == EVO_ACCEL_NONE || st->accel <= 0 || st->maxSpeed <= st->startSpeed) {
        st->accelTimeMs = 0;
        st->startSpeed = st->maxSpeed;
    } else {
        st->accelTimeMs = (int)((float)(st->maxSpeed - st->startSpeed) * 1000.0f / (float)st->accel);
        if (st->accelTimeMs < 0) {
            st->accelTimeMs = 0;
        }
    }

    if (st->slowdowntime < 0) {
        st->slowdowntime = 0;
    }
    if (st->slowdowntime > st->timems) {
        st->slowdowntime = st->timems;
    }
    if (st->accelTimeMs > st->timems - st->slowdowntime) {
        st->accelTimeMs = MAX(0, st->timems - st->slowdowntime);
    }

    st->speed = st->startSpeed;
    st->t0_ms = mp_hal_ticks_ms();
}

static bool pair_step_move_time(evo_motorpair_obj_t *self, evo_pair_exec_t *st) {
    int elapsed = (int)((uint32_t)mp_hal_ticks_ms() - st->t0_ms);

    if (pair_is_stalled(self, st) || elapsed >= st->timems) {
        pair_apply_stop_now(self, st->stopBehavior);
        return true;
    }

    pair_update_encoder_state(self, st);

    st->speed = pair_calc_time_profile_speed(self, st, elapsed);
    pair_apply_speed_and_sync(self, st);

    st->integralIndex++;
    if (st->integralIndex >= EVO_PAIR_INTEGRAL_BUF_SIZE) {
        st->integralIndex = 0;
    }
    st->encPError = st->encError;
    return false;
}

static void pair_begin_time(evo_motorpair_obj_t *self, evo_pair_job_t *job,
    int leftSpeed,
    int rightSpeed,
    int timems,
    int slowdowntime,
    int stopBehavior) {
    evo_pair_exec_t *st = &job->st;
    job->kind = EVO_PAIR_JOB_TIME;
    st->leftSpeed = leftSpeed;
    st->rightSpeed = rightSpeed;
    st->timems = timems;
    st->slowdowntime = slowdowntime;
    st->stopBehavior = stopBehavior;
    st->imuStraight = false;
    st->imuRelative = false;

    self->busy = true;
    pair_init_move_time(self, st);
}

static void pair_run_move_time(evo_motorpair_obj_t *self,
    int leftSpeed,
    int rightSpeed,
    int timems,
    int slowdowntime,
    int stopBehavior) {
    evo_pair_job_t job;
    pair_begin_time(self, &job, leftSpeed, rightSpeed, timems, slowdowntime, stopBehavior);
    pair_run_job(self, &job);
}

static mp_obj_t evo_motorpair_make_new(const mp_obj_type_t *type,
    size_t n_args,
    size_t n_kw,
    const mp_obj_t *all_args) {
    enum { ARG_m1, ARG_m2, ARG_imu };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_m1, MP_ARG_REQUIRED | MP_ARG_OBJ, {.u_obj = MP_OBJ_NULL} },
        { MP_QSTR_m2, MP_ARG_REQUIRED | MP_ARG_OBJ, {.u_obj = MP_OBJ_NULL} },
        { MP_QSTR_imu, MP_ARG_OBJ, {.u_obj = mp_const_none} },
    };

    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all_kw_array(n_args, n_kw, all_args,
        MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    evo_motorpair_obj_t *self = mp_obj_malloc(evo_motorpair_obj_t, type);

    self->m1 = get_native_motor(args[ARG_m1].u_obj);
    self->m2 = get_native_motor(args[ARG_m2].u_obj);
    self->imu = args[ARG_imu].u_obj;
    self->imuHeadingMethod[0] = MP_OBJ_NULL;
    self->imuHeadingMethod[1] = MP_OBJ_NULL;
    self->imuHeadingMethodLoaded = false;
    self->_useIMU = false;

    self->startSpeed = 800;
    self->endSpeed = 800;
    self->accel = 10000;
    self->decel = 10000;
    self->accelerationProfile = EVO_ACCEL_TRAPEZOID;

    self->kpSync = 70;
    self->kiSync = 5;
    self->kdSync = 800;
    self->kpIMU = 1.0f;
    self->kiIMU = 0.0f;
    self->kdIMU = 0.0f;
    self->kpTurnIMU = 20.0f;
    self->kiTurnIMU = 0.0f;
    self->kdTurnIMU = 0.0f;

    self->stopBehavior = EVO_STOP_BRAKE;
    self->stallTimeoutMs = 1000;
    pair_clear_stall(self);
    self->busy = false;
    self->job = NULL;
    self->jobError = MP_OBJ_NULL;

    return MP_OBJ_FROM_PTR(self);
}

static mp_obj_t mp_setStallTimeout(mp_obj_t self_in, mp_obj_t timeout_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    mp_int_t timeout = mp_obj_get_int(timeout_in);
    if (timeout < 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("stall timeout must be >= 0"));
    }
    self->stallTimeoutMs = (uint32_t)timeout;
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mp_setStallTimeout_obj, mp_setStallTimeout);

static mp_obj_t mp_getStallTimeout(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    return mp_obj_new_int_from_uint(self->stallTimeoutMs);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_getStallTimeout_obj, mp_getStallTimeout);

static mp_obj_t mp_getStalled(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    return mp_obj_new_bool(self->stalled);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_getStalled_obj, mp_getStalled);

static mp_obj_t mp_clearStall(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    pair_clear_stall(self);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_clearStall_obj, mp_clearStall);

static mp_obj_t mp_setStartSpeed(mp_obj_t self_in, mp_obj_t v_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    self->startSpeed = abs_i(obj_get_rounded_int(v_in));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mp_setStartSpeed_obj, mp_setStartSpeed);

static mp_obj_t mp_setEndSpeed(mp_obj_t self_in, mp_obj_t v_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    self->endSpeed = abs_i(obj_get_rounded_int(v_in));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mp_setEndSpeed_obj, mp_setEndSpeed);

static mp_obj_t mp_setAcceleration(mp_obj_t self_in, mp_obj_t v_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    self->accel = abs_i(mp_obj_get_int(v_in));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mp_setAcceleration_obj, mp_setAcceleration);

static mp_obj_t mp_getAcceleration(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    return mp_obj_new_int(self->accel);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_getAcceleration_obj, mp_getAcceleration);

static mp_obj_t mp_setDeceleration(mp_obj_t self_in, mp_obj_t v_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    self->decel = abs_i(mp_obj_get_int(v_in));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mp_setDeceleration_obj, mp_setDeceleration);

static mp_obj_t mp_getDeceleration(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    return mp_obj_new_int(self->decel);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_getDeceleration_obj, mp_getDeceleration);

static mp_obj_t mp_setAccelerationProfile(mp_obj_t self_in, mp_obj_t profile_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    self->accelerationProfile = (uint8_t)normalize_acceleration_profile(profile_in);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mp_setAccelerationProfile_obj, mp_setAccelerationProfile);

static mp_obj_t mp_getAccelerationProfile(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    return mp_obj_new_int(self->accelerationProfile);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_getAccelerationProfile_obj, mp_getAccelerationProfile);

static mp_obj_t mp_setStopBehaviour(mp_obj_t self_in, mp_obj_t stop_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    self->stopBehavior = (uint8_t)normalize_stop_behavior_obj(stop_in);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mp_setStopBehaviour_obj, mp_setStopBehaviour);

static mp_obj_t mp_setStopBehavior(mp_obj_t self_in, mp_obj_t stop_in) {
    return mp_setStopBehaviour(self_in, stop_in);
}
static MP_DEFINE_CONST_FUN_OBJ_2(mp_setStopBehavior_obj, mp_setStopBehavior);

static mp_obj_t mp_setSyncPID(size_t n_args, const mp_obj_t *args) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    self->kpSync = mp_obj_get_int(args[1]);
    self->kiSync = mp_obj_get_int(args[2]);
    self->kdSync = mp_obj_get_int(args[3]);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_setSyncPID_obj, 4, 4, mp_setSyncPID);

static mp_obj_t mp_getSyncPID(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);

    mp_obj_t items[3];
    items[0] = mp_obj_new_int(self->kpSync);
    items[1] = mp_obj_new_int(self->kiSync);
    items[2] = mp_obj_new_int(self->kdSync);

    return mp_obj_new_tuple(3, items);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_getSyncPID_obj, mp_getSyncPID);

static mp_obj_t mp_movePower(size_t n_args, const mp_obj_t *args) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    pair_job_cancel(self);
    int left = mp_obj_get_int(args[1]);
    int right = mp_obj_get_int(args[2]);
    pair_check_run_stall(self, left, right);
    self->busy = false;
    evo_motor_run_power_c(self->m1, left);
    evo_motor_run_power_c(self->m2, right);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_movePower_obj, 3, 3, mp_movePower);

static mp_obj_t mp_moveSpeed(size_t n_args, const mp_obj_t *args) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    pair_job_cancel(self);
    int left = obj_get_rounded_int(args[1]);
    int right = obj_get_rounded_int(args[2]);
    pair_check_run_stall(self, left, right);
    self->busy = false;
    evo_motor_run_power_c(self->m1, left);
    evo_motor_run_power_c(self->m2, right);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_moveSpeed_obj, 3, 3, mp_moveSpeed);

// Backward-compatible alias. move() applies raw PWM power.
static mp_obj_t mp_move(size_t n_args, const mp_obj_t *args) {
    return mp_moveSpeed(n_args, args);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_move_obj, 3, 3, mp_move);

// moveDegrees/runDegrees(leftPower, rightPower, degrees[, stopBehavior])
// The encoder synchronization keeps both motors following the requested power ratio.
static mp_obj_t mp_moveDegrees(size_t n_args, const mp_obj_t *args) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    pair_job_cancel(self);
    int leftSpeed = obj_get_rounded_int(args[1]);
    int rightSpeed = obj_get_rounded_int(args[2]);
    int degrees = mp_obj_get_int(args[3]);
    int stopBehavior = (n_args >= 5)
        ? normalize_stop_behavior_obj(args[4])
        : self->stopBehavior;

    pair_run_move_degrees(self, leftSpeed, rightSpeed, degrees, stopBehavior);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_moveDegrees_obj, 4, 5, mp_moveDegrees);


static mp_obj_t mp_moveTime(size_t n_args, const mp_obj_t *args) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    pair_job_cancel(self);
    int leftSpeed = obj_get_rounded_int(args[1]);
    int rightSpeed = obj_get_rounded_int(args[2]);
    int timems = mp_obj_get_int(args[3]);
    int slowdowntime = (n_args >= 5) ? mp_obj_get_int(args[4]) : 200;
    int stopBehavior = (n_args >= 6)
        ? normalize_stop_behavior_obj(args[5])
        : self->stopBehavior;

    if (timems < 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("time must be >= 0"));
    }

    pair_run_move_time(self, leftSpeed, rightSpeed, timems, slowdowntime, stopBehavior);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_moveTime_obj, 4, 6, mp_moveTime);


static mp_obj_t mp_hold(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    pair_job_cancel(self);
    self->busy = false;
    evo_motor_hold_c(self->m1);
    evo_motor_hold_c(self->m2);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_hold_obj, mp_hold);

static mp_obj_t mp_brake(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    pair_job_cancel(self);
    self->busy = false;
    evo_motor_brake_c(self->m1);
    evo_motor_brake_c(self->m2);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_brake_obj, mp_brake);

static mp_obj_t mp_coast(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    pair_job_cancel(self);
    self->busy = false;
    evo_motor_coast_c(self->m1);
    evo_motor_coast_c(self->m2);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_coast_obj, mp_coast);

static mp_obj_t mp_stop(size_t n_args, const mp_obj_t *args) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    pair_job_cancel(self);
    int stopBehavior = (n_args >= 2)
        ? normalize_stop_behavior_obj(args[1])
        : EVO_STOP_BRAKE;

    self->busy = false;
    pair_apply_stop_now(self, stopBehavior);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_stop_obj, 1, 2, mp_stop);

static mp_obj_t mp_resetAngle(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    evo_motor_reset_angle(self->m1);
    evo_motor_reset_angle(self->m2);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_resetAngle_obj, mp_resetAngle);

static mp_obj_t mp_isBusy(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    return mp_obj_new_bool(self->busy);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_isBusy_obj, mp_isBusy);

static mp_obj_t mp_useIMU(mp_obj_t self_in, mp_obj_t enabled_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    bool enabled = mp_obj_is_true(enabled_in);
    if (enabled && self->imu == mp_const_none) {
        mp_raise_ValueError(MP_ERROR_TEXT("no IMU configured"));
    }
    self->_useIMU = enabled;
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mp_useIMU_obj, mp_useIMU);

static mp_obj_t mp_setIMUKp(mp_obj_t self_in, mp_obj_t kp_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    self->kpIMU = (float)mp_obj_get_float(kp_in);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mp_setIMUKp_obj, mp_setIMUKp);

static mp_obj_t mp_setIMUKi(mp_obj_t self_in, mp_obj_t ki_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    self->kiIMU = (float)mp_obj_get_float(ki_in);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mp_setIMUKi_obj, mp_setIMUKi);

static mp_obj_t mp_setIMUKd(mp_obj_t self_in, mp_obj_t kd_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    self->kdIMU = (float)mp_obj_get_float(kd_in);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mp_setIMUKd_obj, mp_setIMUKd);

static mp_obj_t mp_setIMUPD(size_t n_args, const mp_obj_t *args) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    self->kpIMU = (float)mp_obj_get_float(args[1]);
    self->kdIMU = (float)mp_obj_get_float(args[2]);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_setIMUPD_obj, 3, 3, mp_setIMUPD);

static mp_obj_t mp_getIMUPD(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    mp_obj_t items[2] = {
        mp_obj_new_float(self->kpIMU),
        mp_obj_new_float(self->kdIMU),
    };
    return mp_obj_new_tuple(2, items);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_getIMUPD_obj, mp_getIMUPD);

static mp_obj_t mp_setIMUPID(size_t n_args, const mp_obj_t *args) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    self->kpIMU = (float)mp_obj_get_float(args[1]);
    self->kiIMU = (float)mp_obj_get_float(args[2]);
    self->kdIMU = (float)mp_obj_get_float(args[3]);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_setIMUPID_obj, 4, 4, mp_setIMUPID);

static mp_obj_t mp_getIMUPID(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    mp_obj_t items[3] = {
        mp_obj_new_float(self->kpIMU),
        mp_obj_new_float(self->kiIMU),
        mp_obj_new_float(self->kdIMU),
    };
    return mp_obj_new_tuple(3, items);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_getIMUPID_obj, mp_getIMUPID);

static mp_obj_t mp_setIMUTurnKp(mp_obj_t self_in, mp_obj_t kp_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    self->kpTurnIMU = (float)mp_obj_get_float(kp_in);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mp_setIMUTurnKp_obj, mp_setIMUTurnKp);

static mp_obj_t mp_setIMUTurnKi(mp_obj_t self_in, mp_obj_t ki_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    self->kiTurnIMU = (float)mp_obj_get_float(ki_in);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mp_setIMUTurnKi_obj, mp_setIMUTurnKi);

static mp_obj_t mp_setIMUTurnKd(mp_obj_t self_in, mp_obj_t kd_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    self->kdTurnIMU = (float)mp_obj_get_float(kd_in);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(mp_setIMUTurnKd_obj, mp_setIMUTurnKd);

static mp_obj_t mp_setIMUTurnPID(size_t n_args, const mp_obj_t *args) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    self->kpTurnIMU = (float)mp_obj_get_float(args[1]);
    self->kiTurnIMU = (float)mp_obj_get_float(args[2]);
    self->kdTurnIMU = (float)mp_obj_get_float(args[3]);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_setIMUTurnPID_obj, 4, 4, mp_setIMUTurnPID);

static mp_obj_t mp_getIMUTurnPID(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    mp_obj_t items[3] = {
        mp_obj_new_float(self->kpTurnIMU),
        mp_obj_new_float(self->kiTurnIMU),
        mp_obj_new_float(self->kdTurnIMU),
    };
    return mp_obj_new_tuple(3, items);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_getIMUTurnPID_obj, mp_getIMUTurnPID);

// straight(power, degrees[, stopBehavior[, relative]])
// relative=true holds the raw heading at movement start; false holds absolute 0.
static void pair_begin_straight(evo_motorpair_obj_t *self, evo_pair_job_t *job,
    size_t n_args, const mp_obj_t *args) {
    int speed = obj_get_rounded_int(args[1]);
    int degrees = mp_obj_get_int(args[2]);
    int stopBehavior = (n_args >= 4)
        ? normalize_stop_behavior_obj(args[3])
        : self->stopBehavior;
    bool relative = (n_args >= 5) ? mp_obj_is_true(args[4]) : true;

    pair_begin_degrees(self, job, speed, speed, degrees, stopBehavior, self->_useIMU, relative);
}

static mp_obj_t mp_straight(size_t n_args, const mp_obj_t *args) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    pair_job_cancel(self);
    evo_pair_job_t job;
    pair_begin_straight(self, &job, n_args, args);
    pair_run_job(self, &job);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_straight_obj, 3, 5, mp_straight);

static bool pair_step_turn_encoder(evo_motorpair_obj_t *self, evo_pair_job_t *job) {
    evo_pair_exec_t *st = &job->st;
    pair_update_encoder_state(self, st);

    if (pair_is_stalled(self, st) || st->enc >= st->degrees) {
        pair_apply_stop_now(self, st->stopBehavior);
        return true;
    }

    st->speed = pair_calc_degrees_profile_speed(self, st, st->enc);
    int sync = st->encError * self->kpSync
        + (st->encError - st->encPError) * self->kdSync;
    st->lSpeed = clamp_i((st->speed - sync) * st->leftDir, -job->maxPower, job->maxPower);
    st->rSpeed = clamp_i((st->speed + sync) * st->rightDir, -job->maxPower, job->maxPower);
    evo_motor_run_power_c(self->m1, st->lSpeed);
    evo_motor_run_power_c(self->m2, st->rSpeed);

    st->encPError = st->encError;
    return false;
}

static bool pair_step_turn_imu(evo_motorpair_obj_t *self, evo_pair_job_t *job) {
    evo_pair_exec_t *st = &job->st;
    uint32_t now = mp_hal_ticks_ms();

    if ((uint32_t)(now - job->previousMs) >= EVO_IMU_SAMPLE_MS) {
        float heading = pair_get_imu_raw_heading(self);
        job->turnedAngle += pair_heading_error(heading, job->lastHeading);
        job->lastHeading = heading;
        job->error = job->angle - job->turnedAngle;

        uint32_t dt = now - job->previousMs;
        float derivative = 0.0f;
        if (job->hasPrevious && dt > 0) {
            derivative = (job->error - job->previousError) * 1000.0f / (float)dt;
        }

        if (dt > 0) {
            float candidateIntegral = job->turnIntegral
                + job->error * ((float)dt / 1000.0f);
            float candidateOutput = job->error * self->kpTurnIMU
                + candidateIntegral * self->kiTurnIMU
                + derivative * self->kdTurnIMU;
            if (candidateOutput >= -(float)job->maxPower
                && candidateOutput <= (float)job->maxPower) {
                job->turnIntegral = candidateIntegral;
            }
        }

        job->pidOutput = job->error * self->kpTurnIMU
            + job->turnIntegral * self->kiTurnIMU
            + derivative * self->kdTurnIMU;
        job->previousError = job->error;
        job->previousMs = now;
        job->hasPrevious = true;
    }

    bool reachedTarget = fabsf(job->error) <= 1.0f
        || (job->angle > 0.0f && job->turnedAngle >= job->angle)
        || (job->angle < 0.0f && job->turnedAngle <= job->angle)
        || job->angle == 0.0f;

    bool justReached = false;
    if (!job->correcting && reachedTarget) {
        job->correcting = true;
        job->correctionStartMs = now;
        justReached = true;
    }

    if (pair_is_stalled(self, st) || job->maxPower == 0
        || (job->correcting && !justReached
            && (uint32_t)(now - job->correctionStartMs) >= (uint32_t)job->correctionTimeMs)) {
        pair_apply_stop_now(self, st->stopBehavior);
        return true;
    }

    int turnPower;
    if (!job->correcting || justReached) {
        int directedProgress = (int)roundf(job->turnedAngle * (float)job->requestedDirection);
        if (justReached) {
            directedProgress = job->turnDegrees;
        }
        directedProgress = clamp_i(directedProgress, 0, job->turnDegrees);
        int profileSpeed = pair_calc_degrees_profile_speed(self, st, directedProgress);
        int lowerSpeed = MIN(profileSpeed, st->endSpeed);
        int magnitude = abs_i((int)roundf(job->pidOutput));
        magnitude = clamp_i(magnitude, lowerSpeed, profileSpeed);
        turnPower = magnitude * job->requestedDirection;
    } else if (fabsf(job->error) <= 1.0f) {
        turnPower = 0;
    } else {
        int correctionLimit = MIN(job->maxPower, st->endSpeed);
        int minPower = MIN(
            correctionLimit,
            MAX(self->m1->speed_min_power, self->m2->speed_min_power)
            );
        turnPower = clamp_i((int)roundf(job->pidOutput), -correctionLimit, correctionLimit);
        if (job->error > 0.0f && turnPower < minPower) {
            turnPower = minPower;
        } else if (job->error < 0.0f && turnPower > -minPower) {
            turnPower = -minPower;
        }
    }

    pair_update_encoder_state(self, st);
    int sync = st->encError * self->kpSync
        + (st->encError - st->encPError) * self->kdSync;
    int magnitude = abs_i(turnPower);
    sync = clamp_i(sync, -magnitude, magnitude);
    int commandDirection = turnPower < 0 ? -1 : 1;
    int leftPower = clamp_i(
        (magnitude - sync) * commandDirection,
        -job->maxPower,
        job->maxPower
        );
    int rightPower = clamp_i(
        -(magnitude + sync) * commandDirection,
        -job->maxPower,
        job->maxPower
        );

    evo_motor_run_power_c(self->m1, leftPower);
    evo_motor_run_power_c(self->m2, rightPower);

    st->encPError = st->encError;
    return false;
}

static bool pair_step_job(evo_motorpair_obj_t *self, evo_pair_job_t *job) {
    switch (job->kind) {
        case EVO_PAIR_JOB_DEGREES:
            return pair_step_move_degrees(self, &job->st);
        case EVO_PAIR_JOB_TIME:
            return pair_step_move_time(self, &job->st);
        case EVO_PAIR_JOB_TURN_ENCODER:
            return pair_step_turn_encoder(self, job);
        case EVO_PAIR_JOB_TURN_IMU:
            return pair_step_turn_imu(self, job);
        default:
            return true;
    }
}

// turn(power, angle[, stopBehavior[, correctionTimeMs]])
// Raw IMU samples are unwrapped incrementally so signed turns through one full
// rotation work across the sensor's 359 -> 0 boundary.
static void pair_begin_turn(evo_motorpair_obj_t *self, evo_pair_job_t *job,
    size_t n_args, const mp_obj_t *args) {
    int maxPower = abs_i(obj_get_rounded_int(args[1]));
    float angle = (float)mp_obj_get_float(args[2]);
    int stopBehavior = (n_args >= 4)
        ? normalize_stop_behavior_obj(args[3])
        : self->stopBehavior;
    int correctionTimeMs = (n_args >= 5) ? mp_obj_get_int(args[4]) : 300;

    if (angle < -360.0f || angle > 360.0f) {
        mp_raise_ValueError(MP_ERROR_TEXT("angle must be between -360 and 360"));
    }
    if (correctionTimeMs < 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("correction time must be >= 0"));
    }

    int requestedDirection = angle < 0.0f ? -1 : 1;
    int turnDegrees = (int)roundf(fabsf(angle));

    evo_pair_exec_t *st = &job->st;
    job->kind = self->_useIMU ? EVO_PAIR_JOB_TURN_IMU : EVO_PAIR_JOB_TURN_ENCODER;
    st->leftSpeed = maxPower * requestedDirection;
    st->rightSpeed = -maxPower * requestedDirection;
    st->degrees = turnDegrees;
    st->stopBehavior = stopBehavior;
    st->imuStraight = false;
    st->imuRelative = false;

    job->maxPower = maxPower;
    job->requestedDirection = requestedDirection;
    job->turnDegrees = turnDegrees;
    job->correctionTimeMs = correctionTimeMs;

    self->busy = true;
    pair_init_move_degrees(self, st);

    if (job->kind == EVO_PAIR_JOB_TURN_IMU) {
        job->angle = angle;
        job->lastHeading = pair_get_imu_raw_heading(self);
        job->turnedAngle = 0.0f;
        job->previousError = angle;
        job->error = angle;
        job->turnIntegral = 0.0f;
        job->previousMs = mp_hal_ticks_ms();
        job->hasPrevious = false;
        job->pidOutput = angle * self->kpTurnIMU;
        job->correcting = false;
        job->correctionStartMs = 0;
    }
}

static mp_obj_t mp_turn(size_t n_args, const mp_obj_t *args) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    pair_job_cancel(self);
    evo_pair_job_t job;
    pair_begin_turn(self, &job, n_args, args);
    pair_run_job(self, &job);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_turn_obj, 3, 5, mp_turn);

// ---- moves that do not block. start...() takes the same arguments as moveDegrees,
// moveTime, straight and turn, and returns at once. The move is then stepped from a
// timer through the MicroPython scheduler: in between the program's own bytecodes and
// while it waits, with the same pause between loops as the blocking moves. It runs on
// the MicroPython task, so it never uses I2C at the same moment as the program.

#define EVO_PAIR_MAX_JOBS (4)

MP_REGISTER_ROOT_POINTER(mp_obj_t evo_pair_running[4]);

static esp_timer_handle_t pair_timer;
static mp_sched_node_t pair_node;

static void pair_service(mp_sched_node_t *node);

static void pair_timer_callback(void *arg) {
    (void)arg;
    mp_sched_schedule_node(&pair_node, pair_service);
}

static void pair_arm(void) {
    if (!esp_timer_is_active(pair_timer)) {
        esp_timer_start_once(pair_timer, EVO_PAIR_LOOP_MS * 1000);
    }
}

// Forgets the background move, leaving the motors as they are.
static void pair_job_cancel(evo_motorpair_obj_t *self) {
    evo_pair_job_t *job = self->job;
    if (job != NULL && job->kind != EVO_PAIR_JOB_NONE) {
        job->kind = EVO_PAIR_JOB_NONE;
        self->busy = false;
    }
    for (int i = 0; i < EVO_PAIR_MAX_JOBS; i++) {
        if (MP_STATE_PORT(evo_pair_running)[i] == MP_OBJ_FROM_PTR(self)) {
            MP_STATE_PORT(evo_pair_running)[i] = MP_OBJ_NULL;
        }
    }
}

// True while the IMU's bus is in the middle of a transfer for the program.
static bool pair_imu_bus_busy(evo_motorpair_obj_t *self) {
    bool busy = false;
    nlr_buf_t nlr;
    if (nlr_push(&nlr) == 0) {
        busy = mp_obj_is_true(mp_load_attr(mp_load_attr(self->imu, MP_QSTR_i2c), MP_QSTR_busy));
        nlr_pop();
    }
    return busy;
}

static void pair_service(mp_sched_node_t *node) {
    (void)node;
    bool more = false;
    for (int i = 0; i < EVO_PAIR_MAX_JOBS; i++) {
        mp_obj_t obj = MP_STATE_PORT(evo_pair_running)[i];
        if (obj == MP_OBJ_NULL) {
            continue;
        }
        evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(obj);
        evo_pair_job_t *job = self->job;
        bool gyro = job->kind == EVO_PAIR_JOB_TURN_IMU
            || (job->kind == EVO_PAIR_JOB_DEGREES && job->st.imuStraight);
        if (gyro && pair_imu_bus_busy(self)) {
            more = true;
            continue;
        }
        nlr_buf_t nlr;
        if (nlr_push(&nlr) == 0) {
            if (pair_step_job(self, job)) {
                pair_job_cancel(self);
            } else {
                more = true;
            }
            nlr_pop();
        } else {
            // Keep the error for check(). Do not leave the motors running.
            self->jobError = MP_OBJ_FROM_PTR(nlr.ret_val);
            pair_job_cancel(self);
            if (nlr_push(&nlr) == 0) {
                pair_apply_stop_now(self, EVO_STOP_COAST);
                nlr_pop();
            }
        }
    }
    if (more) {
        pair_arm();
    }
}

void evo_motorpair_jobs_reset(void) {
    if (pair_timer != NULL) {
        esp_timer_stop(pair_timer);
    }
    pair_node.callback = NULL;
    for (int i = 0; i < EVO_PAIR_MAX_JOBS; i++) {
        mp_obj_t obj = MP_STATE_PORT(evo_pair_running)[i];
        if (obj == MP_OBJ_NULL) {
            continue;
        }
        nlr_buf_t nlr;
        if (nlr_push(&nlr) == 0) {
            pair_apply_stop_now(MP_OBJ_TO_PTR(obj), EVO_STOP_COAST);
            nlr_pop();
        }
        pair_job_cancel(MP_OBJ_TO_PTR(obj));
    }
}

static evo_pair_job_t *pair_new_job(evo_motorpair_obj_t *self) {
    if (pair_timer == NULL) {
        const esp_timer_create_args_t args = { .callback = pair_timer_callback, .name = "evo_pair" };
        if (esp_timer_create(&args, &pair_timer) != ESP_OK) {
            mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("cannot create the motor timer"));
        }
    }
    pair_job_cancel(self);
    self->jobError = MP_OBJ_NULL;
    if (self->job == NULL) {
        self->job = m_new0(evo_pair_job_t, 1);
    }
    return self->job;
}

// Hands a move that has just been set up to the timer.
static mp_obj_t pair_launch(evo_motorpair_obj_t *self) {
    for (int i = 0; i < EVO_PAIR_MAX_JOBS; i++) {
        if (MP_STATE_PORT(evo_pair_running)[i] == MP_OBJ_NULL) {
            MP_STATE_PORT(evo_pair_running)[i] = MP_OBJ_FROM_PTR(self);
            pair_arm();
            return mp_const_none;
        }
    }
    ((evo_pair_job_t *)self->job)->kind = EVO_PAIR_JOB_NONE;
    self->busy = false;
    pair_apply_stop_now(self, EVO_STOP_COAST);
    mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("too many motor pairs are moving"));
}

static mp_obj_t mp_startDegrees(size_t n_args, const mp_obj_t *args) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    int leftSpeed = obj_get_rounded_int(args[1]);
    int rightSpeed = obj_get_rounded_int(args[2]);
    int degrees = mp_obj_get_int(args[3]);
    int stopBehavior = (n_args >= 5)
        ? normalize_stop_behavior_obj(args[4])
        : self->stopBehavior;
    pair_begin_degrees(self, pair_new_job(self), leftSpeed, rightSpeed, degrees, stopBehavior, false, false);
    return pair_launch(self);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_startDegrees_obj, 4, 5, mp_startDegrees);

static mp_obj_t mp_startTime(size_t n_args, const mp_obj_t *args) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    int leftSpeed = obj_get_rounded_int(args[1]);
    int rightSpeed = obj_get_rounded_int(args[2]);
    int timems = mp_obj_get_int(args[3]);
    int slowdowntime = (n_args >= 5) ? mp_obj_get_int(args[4]) : 200;
    int stopBehavior = (n_args >= 6)
        ? normalize_stop_behavior_obj(args[5])
        : self->stopBehavior;
    if (timems < 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("time must be >= 0"));
    }
    pair_begin_time(self, pair_new_job(self), leftSpeed, rightSpeed, timems, slowdowntime, stopBehavior);
    return pair_launch(self);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_startTime_obj, 4, 6, mp_startTime);

static mp_obj_t mp_startStraight(size_t n_args, const mp_obj_t *args) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    pair_begin_straight(self, pair_new_job(self), n_args, args);
    return pair_launch(self);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_startStraight_obj, 3, 5, mp_startStraight);

static mp_obj_t mp_startTurn(size_t n_args, const mp_obj_t *args) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    pair_begin_turn(self, pair_new_job(self), n_args, args);
    return pair_launch(self);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mp_startTurn_obj, 3, 5, mp_startTurn);

// True while a started move is going.
static mp_obj_t mp_running(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    evo_pair_job_t *job = self->job;
    return mp_obj_new_bool(job != NULL && job->kind != EVO_PAIR_JOB_NONE);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_running_obj, mp_running);

// Raises the error that ended the last started move, if one did.
static mp_obj_t mp_check(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    mp_obj_t error = self->jobError;
    if (error != MP_OBJ_NULL) {
        self->jobError = MP_OBJ_NULL;
        nlr_raise(error);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_check_obj, mp_check);

static mp_obj_t mp_cancel(mp_obj_t self_in) {
    pair_job_cancel(MP_OBJ_TO_PTR(self_in));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(mp_cancel_obj, mp_cancel);


static mp_obj_t evo_motorpair_deinit_method(mp_obj_t self_in) {
    evo_motorpair_obj_t *self = MP_OBJ_TO_PTR(self_in);
    pair_job_cancel(self);
    self->busy = false;
    pair_apply_stop_now(self, EVO_STOP_BRAKE);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(evo_motorpair_deinit_method_obj, evo_motorpair_deinit_method);

static const mp_rom_map_elem_t evo_motorpair_locals_table[] = {
    { MP_ROM_QSTR(MP_QSTR_setStallTimeout),        MP_ROM_PTR(&mp_setStallTimeout_obj) },
    { MP_ROM_QSTR(MP_QSTR_getStallTimeout),        MP_ROM_PTR(&mp_getStallTimeout_obj) },
    { MP_ROM_QSTR(MP_QSTR_getStalled),             MP_ROM_PTR(&mp_getStalled_obj) },
    { MP_ROM_QSTR(MP_QSTR_clearStall),             MP_ROM_PTR(&mp_clearStall_obj) },
    { MP_ROM_QSTR(MP_QSTR_setStartSpeed),          MP_ROM_PTR(&mp_setStartSpeed_obj) },
    { MP_ROM_QSTR(MP_QSTR_setEndSpeed),            MP_ROM_PTR(&mp_setEndSpeed_obj) },
    { MP_ROM_QSTR(MP_QSTR_setAcceleration),        MP_ROM_PTR(&mp_setAcceleration_obj) },
    { MP_ROM_QSTR(MP_QSTR_getAcceleration),        MP_ROM_PTR(&mp_getAcceleration_obj) },
    { MP_ROM_QSTR(MP_QSTR_setDeceleration),        MP_ROM_PTR(&mp_setDeceleration_obj) },
    { MP_ROM_QSTR(MP_QSTR_getDeceleration),        MP_ROM_PTR(&mp_getDeceleration_obj) },

    { MP_ROM_QSTR(MP_QSTR_setAccelerationProfile), MP_ROM_PTR(&mp_setAccelerationProfile_obj) },
    { MP_ROM_QSTR(MP_QSTR_getAccelerationProfile), MP_ROM_PTR(&mp_getAccelerationProfile_obj) },

    { MP_ROM_QSTR(MP_QSTR_setStopBehaviour),       MP_ROM_PTR(&mp_setStopBehaviour_obj) },
    { MP_ROM_QSTR(MP_QSTR_setStopBehavior),        MP_ROM_PTR(&mp_setStopBehavior_obj) },

    { MP_ROM_QSTR(MP_QSTR_setSyncPID),             MP_ROM_PTR(&mp_setSyncPID_obj) },
    { MP_ROM_QSTR(MP_QSTR_getSyncPID),             MP_ROM_PTR(&mp_getSyncPID_obj) },

    { MP_ROM_QSTR(MP_QSTR_move),                   MP_ROM_PTR(&mp_move_obj) },
    { MP_ROM_QSTR(MP_QSTR_moveSpeed),              MP_ROM_PTR(&mp_moveSpeed_obj) },
    { MP_ROM_QSTR(MP_QSTR_movePower),              MP_ROM_PTR(&mp_movePower_obj) },
    { MP_ROM_QSTR(MP_QSTR_moveDegrees),            MP_ROM_PTR(&mp_moveDegrees_obj) },
    { MP_ROM_QSTR(MP_QSTR_runDegrees),             MP_ROM_PTR(&mp_moveDegrees_obj) },
    { MP_ROM_QSTR(MP_QSTR_moveTime),               MP_ROM_PTR(&mp_moveTime_obj) },
    { MP_ROM_QSTR(MP_QSTR_useIMU),                 MP_ROM_PTR(&mp_useIMU_obj) },
    { MP_ROM_QSTR(MP_QSTR_setIMUKp),               MP_ROM_PTR(&mp_setIMUKp_obj) },
    { MP_ROM_QSTR(MP_QSTR_setIMUKi),               MP_ROM_PTR(&mp_setIMUKi_obj) },
    { MP_ROM_QSTR(MP_QSTR_setIMUKd),               MP_ROM_PTR(&mp_setIMUKd_obj) },
    { MP_ROM_QSTR(MP_QSTR_setIMUPD),               MP_ROM_PTR(&mp_setIMUPD_obj) },
    { MP_ROM_QSTR(MP_QSTR_getIMUPD),               MP_ROM_PTR(&mp_getIMUPD_obj) },
    { MP_ROM_QSTR(MP_QSTR_setIMUPID),              MP_ROM_PTR(&mp_setIMUPID_obj) },
    { MP_ROM_QSTR(MP_QSTR_getIMUPID),              MP_ROM_PTR(&mp_getIMUPID_obj) },
    { MP_ROM_QSTR(MP_QSTR_setIMUTurnKp),           MP_ROM_PTR(&mp_setIMUTurnKp_obj) },
    { MP_ROM_QSTR(MP_QSTR_setIMUTurnKi),           MP_ROM_PTR(&mp_setIMUTurnKi_obj) },
    { MP_ROM_QSTR(MP_QSTR_setIMUTurnKd),           MP_ROM_PTR(&mp_setIMUTurnKd_obj) },
    { MP_ROM_QSTR(MP_QSTR_setIMUTurnPID),          MP_ROM_PTR(&mp_setIMUTurnPID_obj) },
    { MP_ROM_QSTR(MP_QSTR_getIMUTurnPID),          MP_ROM_PTR(&mp_getIMUTurnPID_obj) },
    { MP_ROM_QSTR(MP_QSTR_straight),               MP_ROM_PTR(&mp_straight_obj) },
    { MP_ROM_QSTR(MP_QSTR_turn),                   MP_ROM_PTR(&mp_turn_obj) },

    { MP_ROM_QSTR(MP_QSTR_startDegrees),           MP_ROM_PTR(&mp_startDegrees_obj) },
    { MP_ROM_QSTR(MP_QSTR_startTime),              MP_ROM_PTR(&mp_startTime_obj) },
    { MP_ROM_QSTR(MP_QSTR_startStraight),          MP_ROM_PTR(&mp_startStraight_obj) },
    { MP_ROM_QSTR(MP_QSTR_startTurn),              MP_ROM_PTR(&mp_startTurn_obj) },
    { MP_ROM_QSTR(MP_QSTR_running),                MP_ROM_PTR(&mp_running_obj) },
    { MP_ROM_QSTR(MP_QSTR_check),                  MP_ROM_PTR(&mp_check_obj) },
    { MP_ROM_QSTR(MP_QSTR_cancel),                 MP_ROM_PTR(&mp_cancel_obj) },

    { MP_ROM_QSTR(MP_QSTR_hold),                   MP_ROM_PTR(&mp_hold_obj) },
    { MP_ROM_QSTR(MP_QSTR_brake),                  MP_ROM_PTR(&mp_brake_obj) },
    { MP_ROM_QSTR(MP_QSTR_coast),                  MP_ROM_PTR(&mp_coast_obj) },
    { MP_ROM_QSTR(MP_QSTR_stop),                   MP_ROM_PTR(&mp_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_resetAngle),             MP_ROM_PTR(&mp_resetAngle_obj) },

    { MP_ROM_QSTR(MP_QSTR_isBusy),                 MP_ROM_PTR(&mp_isBusy_obj) },
    { MP_ROM_QSTR(MP_QSTR_deinit),                 MP_ROM_PTR(&evo_motorpair_deinit_method_obj) },
};
static MP_DEFINE_CONST_DICT(evo_motorpair_locals_dict, evo_motorpair_locals_table);

MP_DEFINE_CONST_OBJ_TYPE(
    evo_motorpair_type,
    MP_QSTR_EvoMotorPair,
    MP_TYPE_FLAG_NONE,
    make_new, evo_motorpair_make_new,
    locals_dict, &evo_motorpair_locals_dict
    );
