# Bluetooth reconnect hardware validation

Validated September 26, 2026 with the Linux halsim_xrp client, Linux
6.17.0-29-generic, and the project-local BTstack CID correction. Firmware builds
used Arduino-Pico `1.40502.0+sha.227d71e` from the pinned PlatformIO platform.

Before the correction, the device allocated LE CID `0x0080` after `0x007f`.
Linux rejected that response; the device retained the channel and rejected later
requests using the same peer CID. Those attempts persistently fell back to GATT.

After the correction:

| Observation | Result |
| --- | ---: |
| Successful application connections | 159 / 159 |
| L2CAP connections | 158 |
| GATT fallback connections | 1 |
| Attempts with control and status traffic | 159 / 159 |
| Connection timeouts or terminal client errors | 0 |
| Legal CID wraps, `0x007f` to `0x0040` | 2 |
| Device CIDs outside `0x0040..0x007f` | 0 |
| Classic Bluetooth inquiry commands | 0 |

The first physical-link attempt failed during remote feature exchange with
controller status `0x3e` (Connection Failed to be Established). GATT fallback
recovered. Subsequent L2CAP reconnects reused the physical LE connection after
GATT notifications were enabled. These results validate channel reconnects and
CID rollover; they do not represent 159 separate radio connections. The cause
of intermittent fresh-link failures remains unresolved.

Other issues isolated during the investigation:

- GATT controls could arrive while pending status transmission remained pinned
  to a credit-starved L2CAP channel. Transport-switch regressions cover status
  delivery after fallback and delayed callbacks from the prior transport.
- The Linux client previously ignored libuv poll errors, turning immediate
  connection failures into eight-second timeouts. Client-side regressions cover
  error handling, stale callbacks, and a bounded GATT ENOMEM retry.
- A newer host kernel had a separate L2CAP signaling-identifier leak; switching
  kernels removed that failure mode. Classic discovery from KDE Connect also
  delayed LE setup and was disabled for the final run.

Raw captures and detailed investigation notes are retained locally under
`diagnostics/bluetooth/2026-09-26/`; they are not part of the source commit.
Run the native sanitizer suites and both firmware builds as described in
[README](README). Additional hardware tests, including full physical-link
reconnects, are also listed there.

## Dynamic SPSM on XRP Beta, December 2026

A USB-powered Beta was tested disabled on Linux 7.0.0-44-generic with
BlueZ 5.85. The starting 3.0.0 BLE image lacked the SPSM characteristic.
The application name was preserved. Tests used zero-output controls and
Identify. No rename or configuration write was requested.

The read-only characteristic `7d2ea28d-f7bd-485d-9d6a-2c3f0b214a3f`
followed the existing status CCCD. The new client used GATT on the original
image and after rollback to a build from `439f2667a8`. The old client
still exchanged packets over both transports on the standard candidate.
Without clearing the host cache, the independent Linux probe and HALSim
read 0x0081, then 0x0082 on an isolated test build, then found no number
on rollback and read 0x0081 on restoration. The alternate image changed
only the compile-time service number. It is not a release image.

On the restored standard image, 20 spaced and 128 immediate reconnects
all returned status. The trace showed 148 physical link starts, fresh
metadata reads and matching channel opens with no packet CCCD writes in
those cohorts. The median read and channel transactions each took about
30 ms. Unlike the older retained-link workload, these opens crossed
physical disconnects. The native 1,024-allocation test separately exercises
CID recycling. The channel identifier and the SPSM are independent.

Repeat with a known rollback UF2 and the dedicated board disabled. Check
the address type and chip ID before connecting. Use the discovery-only
procedure in [busy-probe.md](busy-probe.md), then check with btmon that
each value read and LE credit-based request occur on the same connection.
Repeat on a build that sets `XRP_TEST_LE_PSM=0x82` while retaining the
normal Bluetooth build flags. Restore the standard Beta image afterward.
Registration failure and missing metadata allocation were exercised in
native tests. No radio test required a deliberately broken release image.
