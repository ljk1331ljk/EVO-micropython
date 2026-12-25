// A copy of what is printed, for a computer connected over Bluetooth. What a
// program prints goes into a small buffer, which EvoDownloadManager sends from.
// Printing never waits for Bluetooth: when the buffer is full, the oldest text
// is dropped, so that the last lines, such as an error, still arrive.

#ifndef EVO_BLE_PRINT_H
#define EVO_BLE_PRINT_H

#include <stddef.h>

// Called for everything written to stdout. Does nothing unless enabled.
void evo_ble_print_push(const char *str, size_t len);
// Forgets the Python callback, before a soft reset.
void evo_ble_print_reset(void);

#endif // EVO_BLE_PRINT_H
