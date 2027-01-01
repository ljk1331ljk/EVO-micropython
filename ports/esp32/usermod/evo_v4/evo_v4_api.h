// C interface between the MicroPython module and the C++ motion controller.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct evo_v4_group evo_v4_group_t;

typedef struct {
    int port;        // 1..6
    int type;        // motor type, selects the profile
    bool flip;       // reverses power and encoder
    int counts;      // encoder counts per turn
} evo_v4_motor_t;

typedef struct {
    float speed, accel, decel; // mm/s and mm/s^2 at the wheel
} evo_v4_limits_t;

// Returns an error message, or NULL.
const char *evo_v4_start(void);
// The RP2354B firmware version, for example 0x00010003 for 1.3.
uint32_t evo_v4_firmware_version(void);
// The motor controller's own firmware. Call evo_v4_start() first.
bool evo_v4_rp_info(uint32_t *version, bool *confirmed, int *slot);
bool evo_v4_rp_confirm(void);
bool evo_v4_rp_update_begin(uint32_t size, uint32_t crc);
bool evo_v4_rp_update_page(uint32_t offset, const uint8_t *data);
bool evo_v4_rp_update_commit(void);
bool evo_v4_rp_update_abort(void);
// The raw encoder counts of M1..M6, without taking any motor.
bool evo_v4_counts(int32_t counts[6]);
// Stops all motors and frees all groups.
void evo_v4_reset(void);

// One motor (count 1) or two that move together. NULL when there are no free groups.
// Groups are identified by id, so that a freed group is never used.
int evo_v4_new(const evo_v4_motor_t *motors, int count);
evo_v4_group_t *evo_v4_get(int id);
void evo_v4_free(int id);

void evo_v4_set_robot(evo_v4_group_t *g, float diameter, float spacing, float trim);
void evo_v4_set_profile(evo_v4_group_t *g, float offset, float per_rpm, float per_accel);
bool evo_v4_begin(evo_v4_group_t *g);
bool evo_v4_move(evo_v4_group_t *g, float c, float h, evo_v4_limits_t limits, int then);
bool evo_v4_move_to(evo_v4_group_t *g, double c, evo_v4_limits_t limits, int then);
bool evo_v4_turn_to(evo_v4_group_t *g, double h, evo_v4_limits_t limits, int then);
bool evo_v4_move_for(evo_v4_group_t *g, float seconds, float direction, evo_v4_limits_t limits, int then);
bool evo_v4_drive(evo_v4_group_t *g, float c, float h, evo_v4_limits_t straight, evo_v4_limits_t turn);
bool evo_v4_drive_until_stalled(evo_v4_group_t *g, float c, evo_v4_limits_t limits, int then, int power_limit);
bool evo_v4_track(evo_v4_group_t *g, double c, float speed);
bool evo_v4_power(evo_v4_group_t *g, int duty);
bool evo_v4_halt(evo_v4_group_t *g, int how);
bool evo_v4_position(evo_v4_group_t *g, double *c, double *h);
void evo_v4_velocity(evo_v4_group_t *g, float *c, float *h);
bool evo_v4_done(evo_v4_group_t *g);
bool evo_v4_ok(evo_v4_group_t *g);
// False while the motors are left alone.
bool evo_v4_active(evo_v4_group_t *g);
bool evo_v4_stalled(evo_v4_group_t *g);
const char *evo_v4_error(evo_v4_group_t *g);
bool evo_v4_use_gyro(evo_v4_group_t *g, bool on);
void evo_v4_forget_heading(evo_v4_group_t *g);
// Why the gyro was not used for the latest move, or NULL.
const char *evo_v4_gyro_error(evo_v4_group_t *g);
// The newest gyro heading in degrees, clockwise positive, without wrapping.
void evo_v4_feed_heading(double degrees);

#ifdef __cplusplus
}
#endif
