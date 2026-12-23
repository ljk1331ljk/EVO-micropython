// Downloads over USB while a program or the program menu is running.
// See evo_usb_link.h.

#include <string.h>

#include "py/runtime.h"
#include "py/mphal.h"

#include "evo_usb_link.h"

#if MICROPY_HW_EVO_USB_LINK

#define FRAME_MAX (600)
#define BUFFER_SIZE (4096)
#define FRAME_TIMEOUT_MS (1000)

static const uint8_t marker[3] = {0x1e, 'E', 'V'};

// Complete frames waiting for Python: channel, length, data.
static uint8_t buffer[BUFFER_SIZE];
static volatile size_t used;

static uint8_t frame[3 + FRAME_MAX];
static size_t matched;     // bytes of the marker seen
static size_t received;    // bytes of channel, length and data
static uint32_t last_byte_ms;

static bool enabled;
static bool menu_stopped;  // the computer stopped the program menu

static void deliver(void) {
    mp_obj_t callback = MP_STATE_PORT(evo_usb_callback);
    if (used && callback != MP_OBJ_NULL) {
        // If the queue is full the next frame tries again.
        mp_sched_schedule(callback, mp_const_none);
    }
}

bool evo_usb_link_rx(int c) {
    if (!enabled) {
        return false;
    }
    uint32_t now = mp_hal_ticks_ms();
    if (matched && now - last_byte_ms > FRAME_TIMEOUT_MS) {
        // A broken frame must not go on swallowing what is typed.
        matched = received = 0;
    }
    last_byte_ms = now;
    if (matched < sizeof(marker)) {
        if (c == marker[matched]) {
            matched++;
            return true;
        }
        matched = c == marker[0] ? 1 : 0;
        return matched != 0;
    }
    frame[received++] = c;
    if (received < 3) {
        return true;
    }
    size_t length = frame[1] | (frame[2] << 8);
    if (length > FRAME_MAX) {
        matched = received = 0;
    } else if (received == 3 + length) {
        if (used + received <= BUFFER_SIZE) {
            memcpy(buffer + used, frame, received);
            used += received;
        }
        matched = received = 0;
        deliver();
    }
    return true;
}

extern ringbuf_t stdin_ringbuf;

void evo_usb_link_line_state(bool dtr) {
    if (!dtr && menu_stopped) {
        // The computer closed the port. Ctrl-B leaves the raw REPL and Ctrl-D
        // restarts, which brings the menu back. A program that is still
        // running finishes first.
        menu_stopped = false;
        ringbuf_put(&stdin_ringbuf, 2);
        ringbuf_put(&stdin_ringbuf, 4);
        mp_hal_wake_main_task();
    }
}

void evo_usb_link_reset(void) {
    // menu_stopped stays: a restart from the raw REPL does not bring the menu
    // back, so closing the port still has to.
    enabled = false;
    matched = received = used = 0;
    MP_STATE_PORT(evo_usb_callback) = MP_OBJ_NULL;
}

// usb_link(callback): takes frames from now on; callback(None) says some came.
static mp_obj_t usb_link(mp_obj_t callback) {
    MP_STATE_PORT(evo_usb_callback) = callback;
    enabled = true;
    menu_stopped = false;  // the menu is running
    deliver();
    return mp_const_none;
}
MP_DEFINE_CONST_FUN_OBJ_1(evo_usb_link_obj, usb_link);

// usb_read(): the frames that have arrived, each channel, length, data.
static mp_obj_t usb_read(void) {
    // Frames are added by the scheduler, which cannot run during this call
    // unless the allocation triggers it, so take the length first.
    size_t length = used;
    vstr_t vstr;
    vstr_init_len(&vstr, length);
    memcpy(vstr.buf, buffer, length);
    memmove(buffer, buffer + length, used - length);
    used -= length;
    return mp_obj_new_bytes_from_vstr(&vstr);
}
MP_DEFINE_CONST_FUN_OBJ_0(evo_usb_read_obj, usb_read);

// usb_menu_stopped(): restart when the computer closes the port.
static mp_obj_t usb_menu_stopped(void) {
    menu_stopped = true;
    return mp_const_none;
}
MP_DEFINE_CONST_FUN_OBJ_0(evo_usb_menu_stopped_obj, usb_menu_stopped);

MP_REGISTER_ROOT_POINTER(mp_obj_t evo_usb_callback);

#endif // MICROPY_HW_EVO_USB_LINK
