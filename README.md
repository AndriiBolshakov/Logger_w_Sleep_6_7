# Peoject env logger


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

Each wake cycle stores a 15-byte binary sensor record in a 4 KiB RAM buffer.
Records contain a packed DS1307 date/time timestamp (2-byte year plus 5 bytes
for month, day, hour, minute, and second), temperature in °C × 100 as a signed
16-bit integer, humidity in % × 100 as a signed 16-bit integer, and pressure
in hPa × 100 as a signed 32-bit integer. Invalid readings are stored as zero.
Full RAM batches are appended to a dedicated 1 MiB raw
flash partition and retained across resets. The firmware scans that partition
on startup and continues at the first erased record. When no complete record
fits, sensor and display tasks stop and an error is logged; the UART console
remains available. The final partial RAM batch is not committed until the RAM
buffer fills. The custom partition table reserves 960 KiB for the app and 1 MiB
for sensor data within the configured 2 MiB flash.
