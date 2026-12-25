// A copy of printed text for Bluetooth. See evo_ble_print.h.
// All functions but the timer's run with the GIL held.

#include "py/runtime.h"

#include "evo_ble_print.h"

#if MICROPY_HW_EVO_BLE_PRINT

#include "esp_timer.h"

#define BUFFER_SIZE (2048)
#define PERIOD_US (30000)

static uint8_t buffer[BUFFER_SIZE];
static size_t head;              // the oldest byte
static volatile size_t used;
static volatile size_t dropped;  // bytes lost since the last read
static bool muted;
static esp_timer_handle_t timer;

// Asks Python to send some, at most once each period.
static void tick(void *arg) {
    mp_obj_t callback = MP_STATE_PORT(evo_ble_print_callback);
    if ((used || dropped) && callback != MP_OBJ_NULL) {
        // If the queue is full the next period tries again.
        mp_sched_schedule(callback, mp_const_none);
    }
}

void evo_ble_print_push(const char *str, size_t len) {
    if (muted || MP_STATE_PORT(evo_ble_print_callback) == MP_OBJ_NULL) {
        return;
    }
    for (size_t i = 0; i < len; i++) {
        if (str[i] == '\r') {
            continue;
        }
        if (used == BUFFER_SIZE) {
            head = (head + 1) % BUFFER_SIZE;
            used--;
            dropped++;
        }
        buffer[(head + used) % BUFFER_SIZE] = str[i];
        used++;
    }
}

void evo_ble_print_reset(void) {
    MP_STATE_PORT(evo_ble_print_callback) = MP_OBJ_NULL;
    head = used = dropped = 0;
    muted = false;
    if (timer != NULL) {
        esp_timer_stop(timer);
    }
}

// ble_print(callback): keeps printed text from now on, and calls callback(None)
// while there is some. ble_print(None) stops and forgets it.
static mp_obj_t ble_print(mp_obj_t callback) {
    if (callback == mp_const_none) {
        evo_ble_print_reset();
        return mp_const_none;
    }
    MP_STATE_PORT(evo_ble_print_callback) = callback;
    if (timer == NULL) {
        const esp_timer_create_args_t args = { .callback = tick, .name = "evo_print" };
        if (esp_timer_create(&args, &timer) != ESP_OK) {
            mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("no timer"));
        }
    }
    esp_timer_stop(timer);
    esp_timer_start_periodic(timer, PERIOD_US);
    return mp_const_none;
}
MP_DEFINE_CONST_FUN_OBJ_1(evo_ble_print_obj, ble_print);

// The length of the UTF-8 character that starts with `c`, or 0 if none does.
static size_t char_length(uint8_t c) {
    if (c < 0x80) {
        return 1;
    }
    if (c >= 0xc2 && c <= 0xdf) {
        return 2;
    }
    if (c >= 0xe0 && c <= 0xef) {
        return 3;
    }
    if (c >= 0xf0 && c <= 0xf4) {
        return 4;
    }
    return 0;
}

// ble_print_read(size): (text, bytes lost before it). The text is at most
// `size` bytes (at least 4) of whole characters; other bytes become "?".
static mp_obj_t ble_print_read(mp_obj_t size_obj) {
    mp_int_t size = mp_obj_get_int(size_obj);
    if (size < 4) {
        size = 4;
    }
    vstr_t vstr;
    vstr_init(&vstr, size);
    size_t lost = dropped;
    dropped = 0;
    while (used) {
        uint8_t c = buffer[head];
        size_t n = char_length(c);
        size_t have = n <= used ? n : used;
        size_t good = 1;
        while (good < have && (buffer[(head + good) % BUFFER_SIZE] & 0xc0) == 0x80) {
            good++;
        }
        bool whole = n != 0 && good == n;
        size_t take = whole ? n : 1;
        if (vstr.len + take > (size_t)size) {
            break;
        }
        if (whole) {
            for (size_t i = 0; i < n; i++) {
                vstr_add_byte(&vstr, buffer[(head + i) % BUFFER_SIZE]);
            }
        } else if (n != 0 && good == used) {
            break;  // the rest of the character is still to come
        } else {
            vstr_add_byte(&vstr, '?');
        }
        head = (head + take) % BUFFER_SIZE;
        used -= take;
    }
    mp_obj_t items[2] = {
        mp_obj_new_str_from_vstr(&vstr),
        mp_obj_new_int_from_uint(lost),
    };
    return mp_obj_new_tuple(2, items);
}
MP_DEFINE_CONST_FUN_OBJ_1(evo_ble_print_read_obj, ble_print_read);

// ble_print_mute(on): for the board's own messages over USB, which are no print.
static mp_obj_t ble_print_mute(mp_obj_t on) {
    muted = mp_obj_is_true(on);
    return mp_const_none;
}
MP_DEFINE_CONST_FUN_OBJ_1(evo_ble_print_mute_obj, ble_print_mute);

MP_REGISTER_ROOT_POINTER(mp_obj_t evo_ble_print_callback);

#endif // MICROPY_HW_EVO_BLE_PRINT
