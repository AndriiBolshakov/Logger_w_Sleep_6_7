# Mini project 6.7

For the ESP32-S3-DevKitC-1, connect the board's USB-to-UART port (not the
native USB port) and select its COM port in the ESP-IDF extension. The console
uses UART0 at 115200 baud. `status` shows the latest reading and RAM/flash
usage; `logoff` and `logon` pause/resume recording; `flush` writes the pending
RAM batch to flash immediately and reports storage status; `erase` erases the
entire sensor log flash partition and RAM buffer, then reports storage status.
The manager enters one-second light sleep between sampling cycles, so commands
sent while the board sleeps may not be received. Sensor samples are still read
and displayed every cycle, but binary RAM-buffer records are written once per
minute.
