# EvoX1EV2 (frozen). Motors M1..M6 are on the RP2354B motor controller,
# which the firmware drives over SPI, so they have no pins here.
from micropython import const
from machine import I2C, Pin

# Sensor port signal pins, CN1..CN4
GPIO1 = const(5)
GPIO2 = const(7)
GPIO3 = const(4)
GPIO4 = const(6)

# Motor ports
M1 = const(1)
M2 = const(2)
M3 = const(3)
M4 = const(4)
M5 = const(5)
M6 = const(6)

# Servo ports, driven directly by the ESP32 through a level shifter
SERVO1 = const(101)
SERVO2 = const(102)
SERVO3 = const(103)
SERVO4 = const(104)
SERVO_GPIOS = {SERVO1: 16, SERVO2: 15, SERVO3: 9, SERVO4: 8}
SERVO_ENABLE_PIN = const(21)

# I2C mux channels
I2C1 = const(0)
I2C2 = const(1)
I2C3 = const(2)
I2C4 = const(3)
I2C5 = const(4)
I2C6 = const(5)
I2C7 = const(6)
I2C8 = const(7)

# Other peripherals. The buttons read low while pressed: SW1, SW10, SW2
# from left to right with the silkscreen upright.
BUTTON_L_PIN = const(46)
BUTTON_C_PIN = const(11)
BUTTON_R_PIN = const(10)
BUZZER_PIN = const(14)
# The program menu stays running, and connected, when a program is downloaded.
KEEP_CONNECTED = True

NEOPIXEL_PIN = const(3)
NEOPIXEL_COUNT = const(4)
# WS2812B-V6: a 0 bit must be high for 220 to 380 ns, shorter than the default.
# (high and low of a 0, high and low of a 1, in ns)
NEOPIXEL_TIMING = (300, 900, 750, 450)
SDA0_PIN = const(1)
SCL0_PIN = const(2)
SDA1_PIN = const(12)
SCL1_PIN = const(13)

# I2C device addresses
TCA9548A_ADDR = const(0x70)
SSD1309_ADDR = const(0x3C)
SSD1309_CHANNEL = const(I2C8)
BATTERY_CHARGER_ADDRESS = const(0x6A)

I2CA = I2C(0, sda=Pin(SDA0_PIN), scl=Pin(SCL0_PIN), freq=400_000)
I2CB = I2C(1, sda=Pin(SDA1_PIN), scl=Pin(SCL1_PIN), freq=400_000)
