# CoilTap

Passive 125 kHz LF sniffer for Flipper Zero. CoilTap listens to a reader
terminal's field instead of energizing a tag, and logs the receive path's
edge timing to a file for offline analysis of the reader-to-tag downlink.

Research tool for identifying which LF protocol a reader speaks (for example
HITAG2, HITAG S or EM4x50) when the stock 125 kHz app cannot decode the tag.
**Use it only on devices you own or are authorized to test.**

## How it works

The Flipper's LF front end can drive the carrier and read a tag, or just run
its comparator and input-capture timer. CoilTap starts the read path, then
calls `furi_hal_rfid_tim_read_pause()` so the Flipper does not emit its own
field. The comparator then responds to transitions in the external field. In
practice it tracks the field's modulation, not the raw carrier, so the
reader's downlink appears as edge bursts and an unmodulated field as
near-silence.

While idle, CoilTap polls the hardware field detector
(`furi_hal_rfid_field_is_present`) and shows whether a reader field is
present and at what carrier frequency, so you can confirm coupling
before recording. During capture each comparator edge is timestamped
from the cycle counter, independent of the paused read timer.

The capture ISR writes one little-endian `uint32` per comparator edge to
`/ext/apps_data/coiltap/<name>.bin`: bit 31 is the comparator level, bits
0..30 are the microseconds since the previous edge. Ther's no thresholding or
reduction, so the downlink's fine timing survives.

## Use

1. Apps -> RFID -> CoilTap -> New capture, type a name.
2. OK to start. Hold the Flipper's back coil to the reader and trigger a read.
3. The idle screen shows the detected field and frequency. OK to start,
   then watch "Edges" and the edges/sec rate climb and "Overruns" stay
   at zero (move closer if not). OK or Back to stop.

## Limits

The receive path is intended to resolve the reader's deep OOK downlink. It
does not reliably resolve a tag's weak load modulation, so CoilTap targets
protocol identification, not recovering tag responses or cracking
authentication.

## License

GPL-3.0
