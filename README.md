# CoilTap

Passive 125 kHz LF sniffer for Flipper Zero. CoilTap listens to a reader
terminal's field instead of energizing a tag, and records the terminal's
command envelope (the reader-to-tag downlink) to a file for offline analysis.

It is a research tool for identifying which LF protocol a reader speaks
(for example HITAG2, HITAG S or EM4x50) when the stock 125 kHz app cannot
decode the tag itself. Use it only on devices you own or are authorized to test.

## How it works

The Flipper's LF front end can drive the carrier and read a tag, or just run
its comparator and input-capture timer. CoilTap starts the read path, then
calls `furi_hal_rfid_tim_read_pause()` so the Flipper does not emit its own
field. The comparator then follows the external reader's carrier. The capture
ISR treats short edge intervals as carrier-present and a long interval as a
field gap (one reader command cell), and writes `(carrier_run_us, gap_us)`
pairs, little-endian `uint32`, to `/ext/apps_data/coiltap/<name>.bin`.

## Use

1. Apps -> RFID -> CoilTap -> New capture, type a name.
2. OK to start. Hold the Flipper's back coil to the reader and trigger a read.
3. OK to stop. Watch "Cells" climb; keep "Overruns" at zero (move closer if not).

## Limits

The front end reliably resolves the reader's deep OOK downlink. It does not
reliably resolve a tag's weak load modulation, so CoilTap identifies the
protocol but does not recover tag responses or crack authentication.

## License

GPL-3.0
