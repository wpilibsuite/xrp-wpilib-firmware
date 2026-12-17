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

## Bounded link retention follow-up, December 15–16, 2026

The 148 fresh links above describe the initial standard build. The follow-up
started with that same build and ended with the standard 0x0081 Beta UF2
`96c39c2dcf830d568907dd478cd32424f94fc6c964cdabdb61e5f36f80088e1f`.
All radio tests used disabled controls with zero outputs.

The trace showed channel shutdown followed by remote physical termination
(0x13), without a host HCI Disconnect command. With the same discovery
client, delaying idle release let 11 of 12 launches reuse the first link
(274 ms median readiness on retained links). With final Linux discovery,
the full measurements were as follows. Timings are request to ready,
median/p95 in milliseconds.

| Workload | Immediate disconnect, original discovery | Delayed release, optimized discovery | Successful links before → after |
|---|---:|---:|---:|
| 128 immediate process launches | 618.88/722.85 | 239.25/243.53 | 128 → 1 |
| 20 launches with 5 s pauses | 598.36/700.59 | 550.05/683.84 | 20 → 20 |
| 20 same-process opens | 636.26/719.92 | 239.62/254.34 | 20 → 1 |

Each cohort returned full status and control echo on every attempt. Each
channel had its own two-byte SPSM read on the same link, without packet
subscription or local MTU exchange. Twelve launches on the alternate build
used 0x0082. Twelve on stock rollback used GATT exclusively. HALSim Identify
passed on both and on restoration.

For reproduction use the disabled driver and commands in allwpilib
`wpinet/doc/bluetooth-le-validation.md`. Measure through physical termination
as well as host Disconnect. After spaced attempts, median/p95 release from
the application stop marker rose from 58.12/59.04 to 343.42/344.25 ms.
Four trials per additional pause showed reuse at 50 and 100 ms, a retry
during teardown at 150, 200, 250 and 300 ms, and a clean new link at 350,
500 and 800 ms. These trials used one adapter. A second controller handoff
and bonded-device behavior still need independent verification.

Run `python3 test/run_native.py` for the idle deadline, bounded extension,
failed reopen, stale callbacks, reused handles, GATT ownership and session
reset checks. Only fakes exercise enabling, watchdog and disabled-start
transitions. The idle timer operates on the physical link only.

## Busy advertising during retained idle time

On December 16 the native regression reproduced anonymous busy advertising
100 ms after L2CAP close on the previous retained build. The fix leaves the
idle marker in place through the asynchronous disconnect request. The
controller stays silent during idle retention. A successful channel reopen
or subscription restores busy reporting. A separate GATT owner keeps its
session. Physical termination restores normal connectable advertising.

The installed standard 0x0081 Beta image has SHA-256
`f077b3b72cf20637a2b11843141e057e4c29077ce1f547cbdda90536f64c47fb`.
The USB status file matched the pre-flash copy. The previous UF2
(`96c39c2dcf83`) and stock rollback were checked before installation.

A preliminary Linux saved-target launch caught a false busy report on
the previous firmware. The formal before and after matrices each passed
128 immediate and 45 delayed launches with no busy detections. The
real HALSim extension read a private copy of the saved settings with
both Bluetooth address overrides unset. The corrected immediate series
measured 843.13/942.97 ms median/p95 to ready from scan entry. All 127
follow-on scans overlapped retention. The direct driver measured
228.21/241.70 ms with a fresh SPSM read on every open and one link for
128 launches. Twenty spaced direct launches measured 343.50/343.62 ms
to physical release.

A second process on the same adapter saw a live busy beacon after a
retained L2CAP reopen and skipped automatic connection. GATT busy reports
were also observed, although one scan missed the report and Linux refused
the ATT connection as busy. The active clients continued through their
final echoes. A second radio was unavailable. For the delay matrix,
measurement commands and limitations see the saved-target section of
allwpilib `wpinet/doc/bluetooth-le-validation.md`. Use `python3 test/run_native.py`
to verify the silent interval and independent ownership deterministically.

## Terminal physical disconnect, December 16, 2026

The prior idle marker suppressed busy advertising but did not prevent a
late open or CCCD enable from clearing it. Idle release now commits the
handle and generation and drops the pending channel reservation before
calling BTstack. Until successful physical completion, late successful
opens are closed, failed opens are ignored, new requests are declined,
and CCCD enables and control writes return ATT Write Not Permitted.
Metadata reads cannot extend the deadline. The 300 ms idle window,
150 ms grace and 450 ms cap are unchanged.

In the installed Arduino-Pico BTstack, `l2cap_cbm_accept_connection` calls
`l2cap_run`. The success event can arrive during acceptance or later when
the response is sent. `gap_disconnect` can emit completion inline for a
missing handle. It returns Command Disallowed for SEND_DISCONNECT and
SENT_DISCONNECT. Wait for the existing completion in those states.
The original fake allowed an immediate retry after a failed completion.
The physical disconnect recovery section below supersedes that result
with tests against the installed HCI state machine.

### Deterministic reproduction

Run `python3 test/run_native.py` with the installed BTstack headers. The
native transport fake extends release with earlier failed reopens, accepts
another incoming request at 449 ms, requests physical disconnect at
450 ms and delivers success at 450.1 ms. Against the pre-fix transport,
three isolated runs failed assertions for an adopted late channel, an
incoming request that was not declined and an accepted late subscription.
Only the native harness reproduced this exact ordering.

The corrected ASan/UBSan suite passed all five transport variants and
1,024 CID allocations. It checks delayed and inline callbacks, failed
opens, rejected and already-pending disconnects, failed completion,
late metadata reads, stale channel events, silence during teardown,
handle reuse, pre-expiry reopen and subscription, watchdog and disabled
start. All four Python busy-probe tests passed. Rebuild with
`pio run -e xrp_beta -e xrp_prod -e xrp_beta_probe`. All three builds
passed. Only the standard Beta ran on hardware.

### Focused hardware check

The dedicated USB Beta ran disabled with neutral controls. The same
Linux clients, private HCI capture procedure and saved-target configuration
as the preceding check were used. Each saved-target launch used the
actual HALSim extension with the address overrides unset. The previous
image was `f077b3b72cf2`. The standard 0x0081 UF2 installed after the
native tests has SHA-256
`cba49f2536768058dba5d444ae94ffe2b520c079bfc4b8e01c7404303d8165c9`.

Median/p95 times in milliseconds. The previous reference used longer
runs. For these small samples the saved-target and release p95 values
are the observed maxima.

| Measurement | Earlier reference | Matched prior image | Terminal release |
|---|---:|---:|---:|
| Direct readiness, 32 immediate | 228.21/241.70 | 229.75/244.65 | 228.54/243.39 |
| Saved-target readiness, 12 immediate | 843.13/942.97 | 877.84/1109.30 | 868.48/976.10 |
| Physical release, 8 spaced | ~343 | 343.33/343.54 | 343.99/344.72 |

Both images passed all 52 attempts with a valid status, matching control
echo, fresh SPSM read and matching L2CAP open each time. Each rapid
series reused one successful physical link for 31 subsequent opens. All
11 subsequent saved-target scans overlapped retention per image. Neither
series reported false busy. Before the change there were six transient
0x3e link failures and retries across the three groups. The corrected
series had no retries or fallbacks. Its slowest saved launch spent 518 ms
scanning and 458 ms on setup. These short runs cannot establish a change
in radio failure rate.

After a retained reopen, a second process on the same adapter saw a
live busy advertisement and stopped after 695 ms without opening a
channel. The owner continued through control echo 499. After release,
automatic startup and a separate forced GATT check passed. The board
was left disconnected and advertising normally with unchanged USB status,
name and saved settings. No second adapter was available. The hardware
runs tested ordinary behavior and did not reproduce the sub-millisecond
race or inject controller failures.

## Physical disconnect recovery, December 16, 2026

### Controller simulation

Run `python3 test/run_native.py` after installing the pinned PlatformIO
framework. The `transport_hci` variant uses the same project-local
`tools/btstack_hci.py` transformation as the board. Its isolated C library
runs the installed HCI implementation, including the command scheduler,
connection records, halt timer and initialization. A simulated transport
counts actual HCI commands and injects events. The existing native fixture
supplies ATT, L2CAP, advertising and the robot. No controller fault was
injected on hardware.

The bundled stack moves from SEND_DISCONNECT to SENT_DISCONNECT before
transmission. It leaves that state set on either error below. A second
GAP request then returns Command Disallowed (0x0c). The original GAP fake
could return success in that situation. Command Status identifies the
opcode without a connection handle. See Bluetooth Core 6.0, Vol 4, Part E,
[sections 4.4, 7.1.6, 7.7.5 and 7.7.15](https://www.bluetooth.com/wp-content/uploads/Files/Specification/HTML/Core-60/out/en/host-controller-interface/host-controller-interface-functional-specification.html).

| Scenario over 60 simulated seconds | Before GAP / HCI | Corrected GAP / HCI |
| --- | ---: | ---: |
| Accepted, completion pending | 1 / 1 | 1 / 1 |
| Failed Disconnection Complete | 2 / 1 | 2 / 2 |
| Rejected Disconnect Command Status | 1 / 1 | 2 / 2 |

The original independent reproducer stranded both failures. For the
comparison above, the simulated link uses BTstack's idle defaults for
Classic and PHY tasks on both versions. A zero-filled connection otherwise
queues Sniff Subrating (0x0811) on rearm and the simple controller never
answers it. The comparison withholds completion on the retry. The permanent
suite additionally completes each retry and verifies discovery and handle
reuse. With the previous transport and unpatched HCI the new test failed
at the second transmitted Disconnect assertion.

The override remembers the handle at command submission under BTstack's
one-command limit and retires it on status, link loss or stack reset.
Failed completion does not reach ATT or L2CAP, which would otherwise tear
down live state. Only an explicit failure on the committed generation can
rearm the stack for the next GAP request. Recheck serialization, event
ordering, cleanup and initialization before updating the pinned hci.c
digest. A source mismatch stops both the build and integration test.

Idle release still uses 300 ms, 150 ms grace and a 450 ms cap. The control
session ends immediately. The first two explicit failures schedule retries
after 50 and 100 ms. A third failure or 64 seconds without a result on
one attempt starts a BTstack power cycle. A queued or pending command is
never repeated on a timer. BTstack's halt watchdog may synthesize cleanup
events. The firmware keeps the session closed and advertising suppressed
until a successful HCI Reset response and WORKING. If the cycle cannot
meet both conditions in 10 seconds, the main loop disables outputs and
requests a board restart outside the Bluetooth lock without saving settings.
The simulated controller can reject Reset and still drive BTstack to
WORKING, which exercises this last resort. The deadlines require a running
firmware loop and responsive stack calls. A physically failed radio or a
CPU hang cannot be repaired by this mechanism.

### USB-powered Beta, normal operation only

Use the preceding disabled-only procedure with the same Linux binaries on
each image. Capture with btmon privately. Run 32 consecutive processes of
`ble_reconnect --disabled <address> rapid`, then 12 immediate restarts of
the real HALSim XRP extension with the saved target and both
`HALSIMXRP_BT_ADDRESS` and `HALSIMXRP_BLUETOOTH_ADDRESS` unset. Run eight
more direct processes with a one-second pause before each. Match each
SPSM read to its channel request, status and control echo. Measure release
from end of traffic to HCI disconnect in the spaced group. Times in ms
are median / nearest-rank p95, including retries and the initial cold link.

| Workload | Earlier reference | Previous image, this run | Recovery image |
| --- | ---: | ---: | ---: |
| Direct readiness, 32 | 228.54 / 243.39 | 240.36 / 257.94 | 230.28 / 260.08 |
| Saved-target readiness, 12 | 868.48 / 976.10 | 843.57 / 1117.62 | 862.83 / 1842.75 |
| Physical release, 8 | 343.99 / 344.72 | 343.08 / 344.01 | 343.36 / 358.53 |

Both images passed 52/52 attempts, each with fresh 0x0081 discovery and
a matching L2CAP open, valid status and echo. Each direct series used one
link without retries. The 31 retained reopens measured 240.35 / 256.53
before and 230.23 / 245.07 after. Seven corrected spaced releases were
342.6 to 343.7 ms. One was about one 15 ms connection interval later.
All eight subsequent spaced connections succeeded. Spaced trials needed
five link retries before and three after.

All 11 subsequent saved scans in each series overlapped the retained
link, with no false busy. They completed discovery after release and
connected on fresh physical links. With 12 samples p95 is the maximum.
The slowest corrected launch had two 0x3e link failures at 688 and 928 ms.
The third link started at 1500 ms, the channel request followed at 1814 ms
and the channel opened at 1843 ms. The two images had two and three
0x3e retries respectively in the saved group.

An additional 32 immediate saved launches on the corrected image passed
with seven retries. Across all 44, readiness was 871.47 / 1203.70,
including ten 0x3e retries on nine launches. All 42 subsequent scans
overlapped retention. All 44 had fresh SPSM reads, L2CAP opens, status
and echo without false busy. For the 35 without retries readiness was
857.17 / 975.86. The increased overall tail is real. The trace places the
extra time in physical link setup before discovery, and these samples
cannot establish a change in radio failure probability.

With an active disabled owner, the same-adapter HALSim observer saw a
busy advertisement and stopped at 696 ms without a channel attempt. The
owner continued through echo 499. Saved startup after release took 764 ms.
Forced GATT passed with an echo. The USB status matched the previous
image and the final scan verified normal advertising, unchanged name,
unchanged saved configuration and no connection. No second adapter was
available. Production and probe images were built only. Hardware testing
did not exercise radio reset, reboot or injected controller errors.

Installed standard Beta 0x0081 UF2 SHA-256
`6582831026a022b24a54472b0b8242d66c72f7a0f7ab147f3d8854ce82481fb3`.
The previous image was retained for rollback.
