import os
import sys
import time
import _evo
from machine import Pin

import evo
from evo import *
from pins import *
from EvoOLED import *
from EvoBattery import *
import EvoPrograms


# =========================
# Display and battery setup
# =========================

EvoDisplay = EvoOLED(I2CA, I2C8)
EvoDisplay.begin()

evo_battery = EvoBattery()


# =========================
# Button setup
# =========================

left_btn = Pin(BUTTON_L_PIN, Pin.IN, Pin.PULL_UP)
right_btn = Pin(BUTTON_R_PIN, Pin.IN, Pin.PULL_UP)
select_btn = Pin(BUTTON_C_PIN, Pin.IN, Pin.PULL_UP)


# =========================
# Project settings
# =========================

PROJECT_ROOT = "/programs"
DOWNLOAD_ORDER_FILE = ".evo_download_order"
BLE_SETTING_ITEM = "__ble_setting__"
# On the EvoX1EV2 a download does not restart the board: the menu stays up,
# stops a running program and runs the new one.
STAYS_CONNECTED = globals().get("KEEP_CONNECTED", False)
# How long the centre button is held to delete a program instead of running it.
HOLD_MS = 1500


# =========================
# Helper functions
# =========================


def show_line(text, line, clear=False, refresh=True):
    EvoDisplay.writeLineToDisplay(str(text), line, clear, refresh)


def get_header():
    try:
        name = evo.get_name()
    except:
        name = "Evo"

    try:
        voltage = evo_battery.getBatteryVoltage()
        return "{}     {:.1f}V".format(name, voltage)
    except:
        return "{} Battery?".format(name)


def button_down(btn):
    if btn.value() == 0:
        time.sleep(0.05)
        return btn.value() == 0
    return False


# The buttons already down at the last look, for the menu that stays connected.
# It must never wait for a release: a button stuck down would stop the menu.
held = set()


def button_pressed(btn):
    down = button_down(btn)
    if not STAYS_CONNECTED:
        return down
    new = down and btn not in held
    if down:
        held.add(btn)
    else:
        held.discard(btn)
    return new


def wait_button_release(btn):
    if not STAYS_CONNECTED:
        while btn.value() == 0:
            time.sleep(0.05)


def let_go(btn):
    """Lets the press that starts a program end before the program can read it.
    Only for a second: a stuck button must not stop the menu."""
    start = time.ticks_ms()
    while btn.value() == 0 and time.ticks_diff(time.ticks_ms(), start) < 1000:
        time.sleep_ms(10)
    time.sleep_ms(20)  # the contacts bounce


def is_dir(path):
    try:
        return os.stat(path)[0] & 0x4000
    except:
        return False


def file_exists(path):
    try:
        os.stat(path)
        return True
    except:
        return False


def ensure_project_root():
    if is_dir(PROJECT_ROOT):
        return

    try:
        os.mkdir(PROJECT_ROOT)
    except:
        pass


def join_path(folder, filename):
    if folder == "/":
        return "/" + filename
    return folder + "/" + filename


def read_int_file(path, default=0):
    try:
        with open(path) as f:
            return int(f.read().strip() or default)
    except:
        return default


def project_download_order(project_path):
    order_path = join_path(project_path, DOWNLOAD_ORDER_FILE)
    order = read_int_file(order_path, 0)

    if order:
        return order

    try:
        st = os.stat(join_path(project_path, "main.py"))
        if len(st) > 8:
            return st[8]
    except:
        pass

    return 0


def get_bluetooth_enabled():
    try:
        return bool(evo.get_bluetooth_enabled())
    except:
        try:
            return bool(evo.get_config().get("bluetooth_enabled", True))
        except:
            return True


def set_bluetooth_enabled(on):
    try:
        return bool(evo.set_bluetooth_enabled(on, False))
    except:
        return False


def bluetooth_label():
    if get_bluetooth_enabled():
        return "Bluetooth: On"

    return "Bluetooth: Off"


def get_project_folders():
    projects = []
    ensure_project_root()

    try:
        names = os.listdir(PROJECT_ROOT)
    except:
        return projects

    for name in names:
        path = join_path(PROJECT_ROOT, name)

        if is_dir(path):
            main_path = join_path(path, "main.py")

            if file_exists(main_path):
                projects.append((project_download_order(path), name))

    projects.sort(key=lambda item: (-item[0], item[1]))
    return [name for _, name in projects]


def get_menu_items():
    return get_project_folders() + [BLE_SETTING_ITEM]


def menu_item_text(item):
    if item == BLE_SETTING_ITEM:
        return bluetooth_label()

    return item


def display_menu(items, selected):
    show_line(get_header(), 0, True, False)
    if items[selected] != BLE_SETTING_ITEM:
        show_line("Hold centre: delete", 1, False, False)

    # Line 0 is header.
    # Lines 1 to 5 are project list.
    visible_rows = 5

    start = 0
    if selected >= visible_rows:
        start = selected - visible_rows + 1

    for row in range(visible_rows):
        idx = start + row

        if idx < len(items):
            prefix = "> " if idx == selected else "  "
            text = prefix + menu_item_text(items[idx])
        else:
            text = ""

        show_line(text, row + 2, False, False)

    show_line("", visible_rows + 2, False, True)


def display_running(project_name):
    show_line(get_header(), 0, True, False)
    show_line("Running:", 1, False, False)
    show_line(project_name, 2, False, True)


def display_end_program(project_name):
    show_line(get_header(), 0, True, False)
    show_line(project_name, 2, False, False)
    show_line("Program ended", 3, False, False)
    show_line("Press select to exit", 4, False, True)


def display_error(error):
    show_line(get_header(), 0, True, False)
    show_line("ERROR", 1, False, False)
    show_line(str(error)[:20], 2, False, True)


def run_project(project_name):
    project_path = join_path(PROJECT_ROOT, project_name)
    main_file = join_path(project_path, "main.py")

    display_running(project_name)

    if STAYS_CONNECTED:
        seen = EvoPrograms.downloads
        try:
            return EvoPrograms.run(main_file, PROJECT_ROOT)
        except Exception as e:
            display_error(e)  # EvoPrograms has printed the traceback
            wait_for_select(seen)
            return False

    try:
        if project_path not in sys.path:
            sys.path.insert(0, project_path)

        with open(main_file) as f:
            code = f.read()

        project_globals = {
            "__name__": "__main__",
            "__file__": main_file,
        }

        exec(code, project_globals)

    except Exception as e:
        display_error(e)

        while True:
            time.sleep(1)

    return True


def held_long(btn):
    """True if the button stays down long enough to mean "delete"."""
    start = time.ticks_ms()
    while btn.value() == 0:
        if time.ticks_diff(time.ticks_ms(), start) >= HOLD_MS:
            return True
        time.sleep_ms(10)
    return False


def confirm_delete(name, seen):
    """Asks before deleting program ``name``. No is selected to begin with."""
    delete = False
    drawn = False
    # The button that opened this page is still down, and may stay down. Only
    # a new press counts.
    down = {btn for btn in (left_btn, right_btn, select_btn) if button_down(btn)}
    while EvoPrograms.downloads == seen:
        if not drawn:
            show_line(get_header(), 0, True, False)
            show_line("Delete program?", 1, False, False)
            show_line(name, 2, False, False)
            show_line(("  " if delete else "> ") + "No", 4, False, False)
            show_line(("> " if delete else "  ") + "Yes, delete", 5, False, True)
            drawn = True
        for btn in (left_btn, right_btn, select_btn):
            if not button_down(btn):
                down.discard(btn)
                continue
            if btn in down:
                continue
            down.add(btn)
            if btn is select_btn:
                wait_button_release(select_btn)
                if delete:
                    delete_project(name)
                note_held_buttons()
                return
            delete = not delete
            drawn = False
        live_tick()
        time.sleep(0.05)


def delete_project(name):
    try:
        EvoPrograms.delete(PROJECT_ROOT, name)
    except (OSError, ValueError) as e:
        display_error(e)
        time.sleep(2)
        return
    manager = sys.modules.get("EvoDownloadManager")
    if manager is not None:
        manager.notify({"op": "PROGRAMS_CHANGED"})


def show_status(line1, line2):
    show_line(get_header(), 0, True, False)
    show_line(line1, 2, False, False)
    show_line(line2, 3, False, True)


def update_motor_controller():
    try:
        from evo import firmware

        firmware.auto_update(show_status, evo_battery.getBatteryVoltage)
    except Exception as e:
        sys.print_exception(e)


def start_usb_downloads():
    try:
        import EvoDownloadManager

        EvoDownloadManager.usb_start()
    except Exception as e:
        sys.print_exception(e)


def note_held_buttons():
    if STAYS_CONNECTED:
        for btn in (left_btn, right_btn, select_btn):
            button_pressed(btn)


def live_tick():
    """Sends live readings to a computer that asked for them."""
    if STAYS_CONNECTED and "EvoLive" in sys.modules:
        try:
            sys.modules["EvoLive"].tick()
        except Exception as e:
            sys.print_exception(e)
            sys.modules["EvoLive"].stop()


def wait_for_select(seen):
    """Waits for the centre button, or for a download newer than ``seen``."""
    note_held_buttons()
    while not button_pressed(select_btn) and EvoPrograms.downloads == seen:
        live_tick()
        time.sleep(0.05)
    wait_button_release(select_btn)


# =========================
# Main launcher
# =========================


def main():
    items = get_menu_items()

    selected = 0
    seen = EvoPrograms.downloads
    deletions = EvoPrograms.deletions
    display_menu(items, selected)
    note_held_buttons()
    if STAYS_CONNECTED:
        EvoPrograms.menu_active = True
        start_usb_downloads()
        # Downloads that arrive meanwhile wait for the menu.
        update_motor_controller()
        display_menu(items, selected)
        # A download that came in while the menu was stopped.
        name = EvoPrograms.take_run_after_restart(PROJECT_ROOT)
        if name:
            EvoPrograms.downloaded(name)

    while True:
        try:
            if EvoPrograms.downloads != seen:
                # Run the new download, and leave it selected afterwards.
                seen = EvoPrograms.downloads
                items = get_menu_items()
                name = EvoPrograms.take_pending()
                selected = items.index(name) if name in items else 0
                display_menu(items, selected)
                if name in items:
                    run_project(name)
                    if EvoPrograms.downloads == seen:
                        items = get_menu_items()
                        selected = items.index(name) if name in items else 0
                        display_menu(items, selected)

            if EvoPrograms.deletions != deletions:
                # Deleted here or by a computer. Keep the selection if it can be.
                deletions = EvoPrograms.deletions
                name = items[selected]
                items = get_menu_items()
                if name in items:
                    selected = items.index(name)
                else:
                    selected = min(selected, len(items) - 1)
                display_menu(items, selected)

            if button_pressed(left_btn):
                selected -= 1

                if selected < 0:
                    selected = len(items) - 1

                display_menu(items, selected)
                wait_button_release(left_btn)

            if button_pressed(right_btn):
                selected += 1

                if selected >= len(items):
                    selected = 0

                display_menu(items, selected)
                wait_button_release(right_btn)

            if button_pressed(select_btn):
                item = items[selected]
                delete = item != BLE_SETTING_ITEM and held_long(select_btn)
                if not delete:
                    wait_button_release(select_btn)

                if delete:
                    confirm_delete(item, seen)
                elif item != BLE_SETTING_ITEM:
                    if STAYS_CONNECTED:
                        let_go(select_btn)
                    if run_project(item):
                        display_end_program(item)
                        wait_for_select(seen)
                else:
                    set_bluetooth_enabled(not get_bluetooth_enabled())

                items = get_menu_items()
                if selected >= len(items):
                    selected = len(items) - 1
                display_menu(items, selected)

            live_tick()
            time.sleep(0.05)
        except KeyboardInterrupt:
            # A download can arrive just as a program ends.
            if not EvoPrograms.take_interrupt():
                raise
        except Exception as e:
            if not STAYS_CONNECTED:
                raise
            # Say what happened and carry on, rather than freeze on the last page.
            sys.print_exception(e)
            display_error(e)
            time.sleep(2)
            items = get_menu_items()
            selected = 0
            display_menu(items, selected)


try:
    main()
except KeyboardInterrupt:
    if STAYS_CONNECTED:
        # Ctrl-C from a program on the computer. Otherwise the screen would
        # keep showing a menu that no longer answers.
        show_line("Menu stopped by USB", 0, True, False)
        show_line("Disconnect or", 2, False, False)
        show_line("press reset", 3, False, True)
        if hasattr(_evo, "usb_menu_stopped"):
            _evo.usb_menu_stopped()
    raise
finally:
    # Back at the prompt, a download has to restart the board again.
    EvoPrograms.menu_active = False
    # Let go of any servo the computer was holding.
    if "EvoLive" in sys.modules:
        sys.modules["EvoLive"].pause()
