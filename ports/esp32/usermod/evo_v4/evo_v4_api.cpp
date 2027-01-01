#include "py/mpconfig.h"
#if MICROPY_HW_EVO_RP2354

#include <new>
#include <string.h>

#include "evo_v4_api.h"
#include "evo_v4_motion.h"

namespace
{
    constexpr int MaxGroups = 16;

    // Python feeds the heading from a timer; the controller reads it at 100 Hz.
    class FedHeading : public EvoHeading
    {
    public:
        bool startHeading() override { return _us && micros() - _us < 200000; }
        bool latestHeading(double &degrees, uint32_t &us) override
        {
            portENTER_CRITICAL(&_mux);
            degrees = _degrees;
            us = _us;
            portEXIT_CRITICAL(&_mux);
            return us != 0;
        }
        void feed(double degrees)
        {
            portENTER_CRITICAL(&_mux);
            _degrees = degrees;
            _us = micros() | 1;
            portEXIT_CRITICAL(&_mux);
        }

    private:
        double _degrees = 0;
        uint32_t _us = 0;
        portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;
    };

    EvoX1EV2 board;
    FedHeading heading;
}

struct evo_v4_group
{
    EvoMotor motors[2];
    EvoMotionGroup group;
    int id;
    evo_v4_group(int count, int id_) : group(&motors[0], count > 1 ? &motors[1] : nullptr), id(id_) {}
};

namespace
{
    evo_v4_group *groups[MaxGroups] = {};
    int nextId = 1;
    bool started = false;

    EvoMotionGroup::Limits limits(const evo_v4_limits_t &l) { return {l.speed, l.accel, l.decel}; }
    MotorStop stop(int how) { return how == 0 ? COAST : how == 1 ? BRAKE : HOLD; }
}

extern "C" {

const char *evo_v4_start(void)
{
    if (started && board.connected())
        return nullptr;
    started = board.begin();
    return started ? nullptr : "the motor controller does not answer";
}

uint32_t evo_v4_firmware_version(void) { return board.firmwareVersion(); }

bool evo_v4_rp_info(uint32_t *version, bool *confirmed, int *slot)
{
    if (!board.connected())
        return false;
    *version = board.firmwareVersion();
    *confirmed = board.confirmed();
    *slot = board.slot();
    return true;
}

bool evo_v4_rp_confirm(void) { return board.confirmFirmware(); }
bool evo_v4_rp_update_begin(uint32_t size, uint32_t crc) { return board.updateBegin(size, crc); }
bool evo_v4_rp_update_page(uint32_t offset, const uint8_t *data) { return board.updatePage(offset, data); }
bool evo_v4_rp_update_commit(void) { return board.updateCommit(); }
bool evo_v4_rp_update_abort(void) { return board.updateAbort(); }

void evo_v4_free(int id)
{
    for (auto *&g : groups)
        if (g && g->id == id)
        {
            delete g;
            g = nullptr;
        }
}

bool evo_v4_counts(int32_t counts[6])
{
    int32_t all[6];
    // Before the first program makes a motor, the engine has no board yet.
    if (!started || !(EvoMotionEngine::counts(all) || board.motorCounts(all)))
        return false;
    memcpy(counts, all, sizeof all);
    return true;
}

void evo_v4_reset(void)
{
    if (!started)
        return;
    EvoMotionEngine::reset();
    board.stopAll();
    for (auto *&g : groups)
    {
        delete g;
        g = nullptr;
    }
}

int evo_v4_new(const evo_v4_motor_t *motors, int count)
{
    for (auto *&slot : groups)
    {
        if (slot)
            continue;
        slot = new (std::nothrow) evo_v4_group(count, nextId);
        if (!slot)
            return 0;
        for (int i = 0; i < count; ++i)
        {
            EvoMotor &m = slot->motors[i];
            m._board = &board;
            m._remotePort = motors[i].port;
            m._motorType = motors[i].type;
            m._motorFlip = m._remoteEncoderFlip = motors[i].flip;
            m._countPerRevolution = motors[i].counts;
        }
        return nextId++;
    }
    return 0;
}

evo_v4_group_t *evo_v4_get(int id)
{
    for (auto *g : groups)
        if (g && g->id == id)
            return g;
    return nullptr;
}

void evo_v4_set_robot(evo_v4_group_t *g, float diameter, float spacing, float trim) { g->group.setRobot(diameter, spacing, trim); }

void evo_v4_set_profile(evo_v4_group_t *g, float offset, float per_rpm, float per_accel)
{
    g->group.profile = {offset, per_rpm, per_accel};
    g->group.customProfile = true;
}

void evo_v4_set_pid(evo_v4_group_t *g, float kp, float ki, float kd) { g->group.setPid(kp, ki, kd); }

bool evo_v4_begin(evo_v4_group_t *g) { return g->group.ready() || g->group.begin(); }
bool evo_v4_move(evo_v4_group_t *g, float c, float h, evo_v4_limits_t l, int then) { return g->group.move(c, h, limits(l), stop(then), false); }
bool evo_v4_move_to(evo_v4_group_t *g, double c, evo_v4_limits_t l, int then) { return g->group.moveTo(c, limits(l), stop(then), false); }
bool evo_v4_turn_to(evo_v4_group_t *g, double h, evo_v4_limits_t l, int then) { return g->group.turnTo(h, limits(l), stop(then), false); }

bool evo_v4_move_for(evo_v4_group_t *g, float seconds, float direction, evo_v4_limits_t l, int then)
{
    return g->group.moveFor(seconds, direction, limits(l), stop(then), false);
}

bool evo_v4_drive(evo_v4_group_t *g, float c, float h, evo_v4_limits_t straight, evo_v4_limits_t turn)
{
    return g->group.drive(c, h, limits(straight), limits(turn));
}

bool evo_v4_drive_until_stalled(evo_v4_group_t *g, float c, evo_v4_limits_t l, int then, int power_limit)
{
    return g->group.driveUntilStalled(c, limits(l), stop(then), power_limit);
}

bool evo_v4_track(evo_v4_group_t *g, double c, float speed) { return g->group.track(c, speed); }
bool evo_v4_power(evo_v4_group_t *g, int duty) { return g->group.power(duty); }
bool evo_v4_halt(evo_v4_group_t *g, int how) { return g->group.halt(stop(how)); }
bool evo_v4_position(evo_v4_group_t *g, double *c, double *h) { return g->group.position(*c, *h); }
void evo_v4_velocity(evo_v4_group_t *g, float *c, float *h) { g->group.velocity(*c, *h); }
bool evo_v4_done(evo_v4_group_t *g) { return g->group.done(); }
bool evo_v4_ok(evo_v4_group_t *g) { return g->group.ok(); }
bool evo_v4_active(evo_v4_group_t *g) { return g->group.active(); }
bool evo_v4_stalled(evo_v4_group_t *g) { return g->group.stalled(); }
const char *evo_v4_error(evo_v4_group_t *g) { return g->group.error(); }
bool evo_v4_use_gyro(evo_v4_group_t *g, bool on) { return g->group.useGyro(on ? &heading : nullptr); }
void evo_v4_forget_heading(evo_v4_group_t *g) { g->group.forgetHeading(); }
void evo_v4_feed_heading(double degrees) { heading.feed(degrees); }

} // extern "C"

#endif // MICROPY_HW_EVO_RP2354
