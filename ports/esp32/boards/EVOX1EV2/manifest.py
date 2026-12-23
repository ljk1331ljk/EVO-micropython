# Freeze standard ESP32 port modules (optional but recommended)
include("$(PORT_DIR)/boards/manifest.py")

# Freeze custom Evo modules
freeze("$(PORT_DIR)/frozen/evo")
freeze("$(BOARD_DIR)", "boot.py")
module("pins.py", base_path=".")
# The motor controller firmware that evo.firmware installs.
module("rp2354_firmware.py", base_path="$(BOARD_DIR)")
