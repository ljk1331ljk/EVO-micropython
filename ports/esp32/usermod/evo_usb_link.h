// Downloads over USB while a program or the program menu is running.
//
// The computer wraps what it would write over Bluetooth in a frame:
//     1E 45 56 <channel: 'C' or 'D'> <length: 2 bytes, low first> <data>
// Frames are taken out of the incoming serial stream, so they are neither typed
// at the REPL nor seen by input(), and a 0x03 inside one does not stop anything.
#ifndef EVO_USB_LINK_H
#define EVO_USB_LINK_H

#include <stdbool.h>

// For each byte from the computer. True if it belongs to a frame.
bool evo_usb_link_rx(int c);
// The computer opened (dtr) or closed the serial port.
void evo_usb_link_line_state(bool dtr);
void evo_usb_link_reset(void);

#endif // EVO_USB_LINK_H
