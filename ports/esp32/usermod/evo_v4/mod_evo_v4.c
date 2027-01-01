// _evo_v4: motors of the EvoX1EV2. Used through the evo package;
// lengths are mm at the wheel, as in evo_v4_motion.h.
#include "py/mpconfig.h"
#if MICROPY_HW_EVO_RP2354

#include "py/runtime.h"
#include "evo_v4_api.h"

typedef struct {
    mp_obj_base_t base;
    int id;
} group_obj_t;

static const mp_obj_type_t group_type;

static evo_v4_group_t *get(mp_obj_t self_in) {
    group_obj_t *self = MP_OBJ_TO_PTR(self_in);
    evo_v4_group_t *g = evo_v4_get(self->id);
    if (g == NULL) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("motor object was closed"));
    }
    return g;
}

static void check(evo_v4_group_t *g, bool ok) {
    if (!ok) {
        mp_raise_msg_varg(&mp_type_OSError, MP_ERROR_TEXT("%s"), evo_v4_error(g));
    }
}

static evo_v4_limits_t limits(const mp_obj_t *a) {
    evo_v4_limits_t l = { mp_obj_get_float(a[0]), mp_obj_get_float(a[1]), mp_obj_get_float(a[2]) };
    return l;
}

// Group(((port, type, flip, counts_per_turn), ...)) with one or two motors.
static mp_obj_t group_make_new(const mp_obj_type_t *type, size_t n_args, size_t n_kw, const mp_obj_t *args) {
    mp_arg_check_num(n_args, n_kw, 1, 1, false);
    size_t count;
    mp_obj_t *items;
    mp_obj_get_array(args[0], &count, &items);
    if (count < 1 || count > 2) {
        mp_raise_ValueError(MP_ERROR_TEXT("one or two motors"));
    }
    evo_v4_motor_t motors[2];
    for (size_t i = 0; i < count; i++) {
        mp_obj_t *m;
        mp_obj_get_array_fixed_n(items[i], 4, &m);
        motors[i].port = mp_obj_get_int(m[0]);
        motors[i].type = mp_obj_get_int(m[1]);
        motors[i].flip = mp_obj_is_true(m[2]);
        motors[i].counts = mp_obj_get_int(m[3]);
        if (motors[i].port < 1 || motors[i].port > 6 || motors[i].counts <= 0) {
            mp_raise_ValueError(MP_ERROR_TEXT("invalid motor port or counts"));
        }
    }
    const char *error = evo_v4_start();
    if (error != NULL) {
        mp_raise_msg_varg(&mp_type_OSError, MP_ERROR_TEXT("%s"), error);
    }
    group_obj_t *self = mp_obj_malloc(group_obj_t, type);
    self->id = evo_v4_new(motors, count);
    if (self->id == 0) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("too many motor objects"));
    }
    return MP_OBJ_FROM_PTR(self);
}

static mp_obj_t group_close(mp_obj_t self_in) {
    evo_v4_free(((group_obj_t *)MP_OBJ_TO_PTR(self_in))->id);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(group_close_obj, group_close);

static mp_obj_t group_set_robot(size_t n_args, const mp_obj_t *args) {
    evo_v4_set_robot(get(args[0]), mp_obj_get_float(args[1]), mp_obj_get_float(args[2]), mp_obj_get_float(args[3]));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(group_set_robot_obj, 4, 4, group_set_robot);

static mp_obj_t group_set_profile(size_t n_args, const mp_obj_t *args) {
    evo_v4_set_profile(get(args[0]), mp_obj_get_float(args[1]), mp_obj_get_float(args[2]), mp_obj_get_float(args[3]));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(group_set_profile_obj, 4, 4, group_set_profile);

static mp_obj_t group_set_pid(size_t n_args, const mp_obj_t *args) {
    evo_v4_set_pid(get(args[0]), mp_obj_get_float(args[1]), mp_obj_get_float(args[2]), mp_obj_get_float(args[3]));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(group_set_pid_obj, 4, 4, group_set_pid);

static mp_obj_t group_begin(mp_obj_t self_in) {
    evo_v4_group_t *g = get(self_in);
    check(g, evo_v4_begin(g));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(group_begin_obj, group_begin);

// move(c, h, speed, accel, decel, then)
static mp_obj_t group_move(size_t n_args, const mp_obj_t *args) {
    evo_v4_group_t *g = get(args[0]);
    check(g, evo_v4_move(g, mp_obj_get_float(args[1]), mp_obj_get_float(args[2]), limits(&args[3]), mp_obj_get_int(args[6])));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(group_move_obj, 7, 7, group_move);

// move_to(c, speed, accel, decel, then)
static mp_obj_t group_move_to(size_t n_args, const mp_obj_t *args) {
    evo_v4_group_t *g = get(args[0]);
    check(g, evo_v4_move_to(g, mp_obj_get_float(args[1]), limits(&args[2]), mp_obj_get_int(args[5])));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(group_move_to_obj, 6, 6, group_move_to);

// turn_to(h, speed, accel, decel, then)
static mp_obj_t group_turn_to(size_t n_args, const mp_obj_t *args) {
    evo_v4_group_t *g = get(args[0]);
    check(g, evo_v4_turn_to(g, mp_obj_get_float(args[1]), limits(&args[2]), mp_obj_get_int(args[5])));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(group_turn_to_obj, 6, 6, group_turn_to);

// move_for(seconds, direction, speed, accel, decel, then)
static mp_obj_t group_move_for(size_t n_args, const mp_obj_t *args) {
    evo_v4_group_t *g = get(args[0]);
    check(g, evo_v4_move_for(g, mp_obj_get_float(args[1]), mp_obj_get_float(args[2]), limits(&args[3]), mp_obj_get_int(args[6])));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(group_move_for_obj, 7, 7, group_move_for);

// drive(c, h, speed, accel, decel, turn_speed, turn_accel, turn_decel)
static mp_obj_t group_drive(size_t n_args, const mp_obj_t *args) {
    evo_v4_group_t *g = get(args[0]);
    check(g, evo_v4_drive(g, mp_obj_get_float(args[1]), mp_obj_get_float(args[2]), limits(&args[3]), limits(&args[6])));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(group_drive_obj, 9, 9, group_drive);

// drive_until_stalled(c, speed, accel, decel, then, power_limit)
static mp_obj_t group_drive_until_stalled(size_t n_args, const mp_obj_t *args) {
    evo_v4_group_t *g = get(args[0]);
    check(g, evo_v4_drive_until_stalled(g, mp_obj_get_float(args[1]), limits(&args[2]), mp_obj_get_int(args[5]), mp_obj_get_int(args[6])));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(group_drive_until_stalled_obj, 7, 7, group_drive_until_stalled);

static mp_obj_t group_track(mp_obj_t self_in, mp_obj_t c, mp_obj_t speed) {
    evo_v4_group_t *g = get(self_in);
    check(g, evo_v4_track(g, mp_obj_get_float(c), mp_obj_get_float(speed)));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_3(group_track_obj, group_track);

static mp_obj_t group_power(mp_obj_t self_in, mp_obj_t duty) {
    evo_v4_group_t *g = get(self_in);
    check(g, evo_v4_power(g, mp_obj_get_int(duty)));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(group_power_obj, group_power);

static mp_obj_t group_halt(mp_obj_t self_in, mp_obj_t how) {
    evo_v4_group_t *g = get(self_in);
    check(g, evo_v4_halt(g, mp_obj_get_int(how)));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(group_halt_obj, group_halt);

static mp_obj_t group_position(mp_obj_t self_in) {
    evo_v4_group_t *g = get(self_in);
    check(g, evo_v4_begin(g));
    double c, h;
    if (!evo_v4_position(g, &c, &h)) {
        mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("the motor controller does not answer"));
    }
    mp_obj_t items[2] = { mp_obj_new_float(c), mp_obj_new_float(h) };
    return mp_obj_new_tuple(2, items);
}
static MP_DEFINE_CONST_FUN_OBJ_1(group_position_obj, group_position);

static mp_obj_t group_velocity(mp_obj_t self_in) {
    float c, h;
    evo_v4_velocity(get(self_in), &c, &h);
    mp_obj_t items[2] = { mp_obj_new_float(c), mp_obj_new_float(h) };
    return mp_obj_new_tuple(2, items);
}
static MP_DEFINE_CONST_FUN_OBJ_1(group_velocity_obj, group_velocity);

static mp_obj_t group_done(mp_obj_t self_in) {
    return mp_obj_new_bool(evo_v4_done(get(self_in)));
}
static MP_DEFINE_CONST_FUN_OBJ_1(group_done_obj, group_done);

static mp_obj_t group_active(mp_obj_t self_in) {
    return mp_obj_new_bool(evo_v4_active(get(self_in)));
}
static MP_DEFINE_CONST_FUN_OBJ_1(group_active_obj, group_active);

static mp_obj_t group_stalled(mp_obj_t self_in) {
    return mp_obj_new_bool(evo_v4_stalled(get(self_in)));
}
static MP_DEFINE_CONST_FUN_OBJ_1(group_stalled_obj, group_stalled);

// Raises if the last move ended with a problem.
static mp_obj_t group_check(mp_obj_t self_in) {
    evo_v4_group_t *g = get(self_in);
    check(g, evo_v4_ok(g));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(group_check_obj, group_check);

static mp_obj_t group_use_gyro(mp_obj_t self_in, mp_obj_t on) {
    evo_v4_group_t *g = get(self_in);
    check(g, evo_v4_use_gyro(g, mp_obj_is_true(on)));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(group_use_gyro_obj, group_use_gyro);

static mp_obj_t group_forget_heading(mp_obj_t self_in) {
    evo_v4_forget_heading(get(self_in));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(group_forget_heading_obj, group_forget_heading);

static const mp_rom_map_elem_t group_locals_table[] = {
    { MP_ROM_QSTR(MP_QSTR_close), MP_ROM_PTR(&group_close_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_robot), MP_ROM_PTR(&group_set_robot_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_profile), MP_ROM_PTR(&group_set_profile_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_pid), MP_ROM_PTR(&group_set_pid_obj) },
    { MP_ROM_QSTR(MP_QSTR_begin), MP_ROM_PTR(&group_begin_obj) },
    { MP_ROM_QSTR(MP_QSTR_move), MP_ROM_PTR(&group_move_obj) },
    { MP_ROM_QSTR(MP_QSTR_move_to), MP_ROM_PTR(&group_move_to_obj) },
    { MP_ROM_QSTR(MP_QSTR_turn_to), MP_ROM_PTR(&group_turn_to_obj) },
    { MP_ROM_QSTR(MP_QSTR_move_for), MP_ROM_PTR(&group_move_for_obj) },
    { MP_ROM_QSTR(MP_QSTR_drive), MP_ROM_PTR(&group_drive_obj) },
    { MP_ROM_QSTR(MP_QSTR_drive_until_stalled), MP_ROM_PTR(&group_drive_until_stalled_obj) },
    { MP_ROM_QSTR(MP_QSTR_track), MP_ROM_PTR(&group_track_obj) },
    { MP_ROM_QSTR(MP_QSTR_power), MP_ROM_PTR(&group_power_obj) },
    { MP_ROM_QSTR(MP_QSTR_halt), MP_ROM_PTR(&group_halt_obj) },
    { MP_ROM_QSTR(MP_QSTR_position), MP_ROM_PTR(&group_position_obj) },
    { MP_ROM_QSTR(MP_QSTR_velocity), MP_ROM_PTR(&group_velocity_obj) },
    { MP_ROM_QSTR(MP_QSTR_done), MP_ROM_PTR(&group_done_obj) },
    { MP_ROM_QSTR(MP_QSTR_active), MP_ROM_PTR(&group_active_obj) },
    { MP_ROM_QSTR(MP_QSTR_stalled), MP_ROM_PTR(&group_stalled_obj) },
    { MP_ROM_QSTR(MP_QSTR_check), MP_ROM_PTR(&group_check_obj) },
    { MP_ROM_QSTR(MP_QSTR_use_gyro), MP_ROM_PTR(&group_use_gyro_obj) },
    { MP_ROM_QSTR(MP_QSTR_forget_heading), MP_ROM_PTR(&group_forget_heading_obj) },
};
static MP_DEFINE_CONST_DICT(group_locals_dict, group_locals_table);

static MP_DEFINE_CONST_OBJ_TYPE(
    group_type,
    MP_QSTR_Group,
    MP_TYPE_FLAG_NONE,
    make_new, group_make_new,
    locals_dict, &group_locals_dict
    );

static mp_obj_t mod_feed_heading(mp_obj_t degrees) {
    evo_v4_feed_heading(mp_obj_get_float(degrees));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_feed_heading_obj, mod_feed_heading);

// The raw encoder counts of M1..M6, or None if the controller does not answer.
static mp_obj_t mod_counts(void) {
    int32_t counts[6];
    if (evo_v4_start() != NULL || !evo_v4_counts(counts)) {
        return mp_const_none;
    }
    mp_obj_t items[6];
    for (int i = 0; i < 6; ++i) {
        items[i] = mp_obj_new_int(counts[i]);
    }
    return mp_obj_new_tuple(6, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_counts_obj, mod_counts);

static mp_obj_t mod_stop_all(void) {
    evo_v4_reset();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_stop_all_obj, mod_stop_all);

// (major, minor) of the RP2354B firmware.
static mp_obj_t mod_firmware_version(void) {
    const char *error = evo_v4_start();
    if (error != NULL) {
        mp_raise_msg_varg(&mp_type_OSError, MP_ERROR_TEXT("%s"), error);
    }
    uint32_t v = evo_v4_firmware_version();
    mp_obj_t items[2] = { MP_OBJ_NEW_SMALL_INT(v >> 16), MP_OBJ_NEW_SMALL_INT(v & 0xffff) };
    return mp_obj_new_tuple(2, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_firmware_version_obj, mod_firmware_version);

static void start(void) {
    const char *error = evo_v4_start();
    if (error != NULL) {
        mp_raise_msg_varg(&mp_type_OSError, MP_ERROR_TEXT("%s"), error);
    }
}

// (major, minor, confirmed, slot), for evo/firmware.py. The rp_ functions
// below return False when the controller refuses or does not answer.
static mp_obj_t mod_rp_info(void) {
    start();
    uint32_t version;
    bool confirmed;
    int slot;
    if (!evo_v4_rp_info(&version, &confirmed, &slot)) {
        mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("the motor controller does not answer"));
    }
    mp_obj_t items[4] = {
        MP_OBJ_NEW_SMALL_INT(version >> 16), MP_OBJ_NEW_SMALL_INT(version & 0xffff),
        mp_obj_new_bool(confirmed), MP_OBJ_NEW_SMALL_INT(slot)
    };
    return mp_obj_new_tuple(4, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_rp_info_obj, mod_rp_info);

static mp_obj_t mod_rp_confirm(void) {
    start();
    return mp_obj_new_bool(evo_v4_rp_confirm());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_rp_confirm_obj, mod_rp_confirm);

static mp_obj_t mod_rp_update_begin(mp_obj_t size, mp_obj_t crc) {
    start();
    return mp_obj_new_bool(evo_v4_rp_update_begin(mp_obj_get_int_truncated(size), mp_obj_get_int_truncated(crc)));
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_rp_update_begin_obj, mod_rp_update_begin);

static mp_obj_t mod_rp_update_page(mp_obj_t offset, mp_obj_t data) {
    start();
    mp_buffer_info_t page;
    mp_get_buffer_raise(data, &page, MP_BUFFER_READ);
    if (page.len != 256) {
        mp_raise_ValueError(MP_ERROR_TEXT("a page is 256 bytes"));
    }
    return mp_obj_new_bool(evo_v4_rp_update_page(mp_obj_get_int_truncated(offset), page.buf));
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_rp_update_page_obj, mod_rp_update_page);

static mp_obj_t mod_rp_update_commit(void) {
    start();
    return mp_obj_new_bool(evo_v4_rp_update_commit());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_rp_update_commit_obj, mod_rp_update_commit);

static mp_obj_t mod_rp_update_abort(void) {
    start();
    return mp_obj_new_bool(evo_v4_rp_update_abort());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_rp_update_abort_obj, mod_rp_update_abort);

static const mp_rom_map_elem_t evo_v4_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR__evo_v4) },
    { MP_ROM_QSTR(MP_QSTR_Group), MP_ROM_PTR(&group_type) },
    { MP_ROM_QSTR(MP_QSTR_feed_heading), MP_ROM_PTR(&mod_feed_heading_obj) },
    { MP_ROM_QSTR(MP_QSTR_counts), MP_ROM_PTR(&mod_counts_obj) },
    { MP_ROM_QSTR(MP_QSTR_stop_all), MP_ROM_PTR(&mod_stop_all_obj) },
    { MP_ROM_QSTR(MP_QSTR_firmware_version), MP_ROM_PTR(&mod_firmware_version_obj) },
    { MP_ROM_QSTR(MP_QSTR_rp_info), MP_ROM_PTR(&mod_rp_info_obj) },
    { MP_ROM_QSTR(MP_QSTR_rp_confirm), MP_ROM_PTR(&mod_rp_confirm_obj) },
    { MP_ROM_QSTR(MP_QSTR_rp_update_begin), MP_ROM_PTR(&mod_rp_update_begin_obj) },
    { MP_ROM_QSTR(MP_QSTR_rp_update_page), MP_ROM_PTR(&mod_rp_update_page_obj) },
    { MP_ROM_QSTR(MP_QSTR_rp_update_commit), MP_ROM_PTR(&mod_rp_update_commit_obj) },
    { MP_ROM_QSTR(MP_QSTR_rp_update_abort), MP_ROM_PTR(&mod_rp_update_abort_obj) },
};
static MP_DEFINE_CONST_DICT(evo_v4_globals, evo_v4_globals_table);

const mp_obj_module_t mp_module_evo_v4 = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&evo_v4_globals,
};

MP_REGISTER_MODULE(MP_QSTR__evo_v4, mp_module_evo_v4);

#endif // MICROPY_HW_EVO_RP2354
