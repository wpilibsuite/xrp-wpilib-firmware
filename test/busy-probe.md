# Testing XRP in-use advertisements

The standard firmware advertises usage during an active session. To test it, connect
with the simulator, keep the Driver Station disabled, and edit **Computer label**.
Use **Scan** on another computer or the observer in step 3 below. Verify that
clearing the label shows **In use** and disconnecting restores normal discovery.

When the last L2CAP channel closes with no GATT owner or subscription,
the retained link should be silent. Check at 100 ms and through physical
release. A successful channel reopen or a new status subscription restores
non-connectable busy advertising. An unsuccessful reopen stays silent.
Normal connectable discovery resumes only after physical disconnect.
Closing an unused channel must preserve an independent GATT owner's beacon.

The optional probe builds also support test commands to turn advertising on
and off during a single connection. Only these builds support the A/B commands. After scanning, use
`python3 test/busy_probe.py ADDRESS --discover` with ordinary firmware for a
fresh read without subscribing. Both transports require python3-dbus and an
idle dedicated device. Use `--adapter hci0` and add `--random` if applicable.
Missing metadata fails the L2CAP test. Use `--gatt` for the forced comparison.

## Run the experiment

1. Build the probe for the board, then flash the matching UF2 using the normal
   BOOTSEL procedure. Keep the Driver Station disabled and close the simulator.

   ```sh
   pio run -e xrp_beta_probe
   # For production hardware, use xrp_prod_probe instead.
   ```

2. Find the idle XRP with `bluetoothctl --timeout 8 scan le`. Check the name and
   board ID against `XRP-Status.txt` on PICODISK. Use the address type shown by
   `bluetoothctl info ADDRESS`. The L2CAP client defaults to public addresses
   and supports `--random`.

3. On Linux start the observer in a separate terminal or on a second computer.
   It needs Python 3, python3-dbus, python3-gi and BlueZ. The observer listens
   for new service data reports and never connects to the XRP. BlueZ may do
   active scanning, but the complete label is in the primary advertisement.

   ```sh
   python3 test/observe_busy.py --board a1b2-c3d4 --seconds 90
   ```

4. Use the correct board ID and address in the client. Choose a label that can
   be shared publicly. Anyone in radio range can read it and it is unauthenticated.
   Use 1–8 printable ASCII characters. Run each transport separately.

   ```sh
   python3 test/busy_probe.py ADDRESS --board a1b2-c3d4 --label 'Table 07'
   python3 test/busy_probe.py ADDRESS --board a1b2-c3d4 --label 'Team 3' --gatt
   ```

   The GATT option uses BlueZ and python3-dbus on the controlling computer.
   The client sends disabled, zero-output controls at 50 Hz. Each round compares
   an advertising-off window with an advertising-on window on the same link.
   Verify bit 20 or 21 is set, all three configuration results are zero in the on
   windows, and the observer sees the requested ID and label only while on.
   The XRP may initially advertise without a label before the first off window.
   Repeat with discovery off for timing measurements.

5. Disconnect and confirm the regular name is discoverable again. To remove
   the probe, flash the matching standard `xrp_beta` or `xrp_prod` build.

## What the probe measures

The firmware reads LE Supported States once, after BTstack is ready. Bit 20
means a peripheral connection and non-connectable, non-scannable advertising
can coexist. Bit 21 also permits scan responses containing the device name.
When supported, the test requests a one-second advertising interval
and changes the BTstack peripheral limit only while the non-connectable
parameters are selected. The normal extra-peer checks stay active.

The 31-byte advertising budget fits one 128-bit Service Data field. It contains
the XRP service UUID, version 1, the four board ID bytes in display order and
the label. No scan response is needed. The board name and configuration stay
unchanged. The label lasts only for the current control session.

Test-only packets begin with `58 50 00 10 00` in hex. The next byte selects
stop (0), start (1, followed by the label), or query (2). They are accepted
only on the controlling transport and never feed the watchdog. A query returns
`58 50 00 20 00`, the HCI query result, LE states byte 2, requested advertising
state, parameter/data/enable completion results, and the four ID bytes. The
observer independently verifies actual reception.

Adjusted round-trip time uses the first status echo of each control sequence,
subtracting the XRP-reported time since that control arrived. A status reports
only the latest control, so several controls arriving in one connection event
can produce a single distinct echo. Echo counts alone cannot measure packet
loss. The script also measures status inter-arrival times and sequence gaps
within each window.

## Original XRP Beta results at a 250 ms advertising interval

The RP2040 Beta reported LE state bits 20 and 21, and returned success for
the advertising parameters, data and enable commands. On Linux the observer
received `Table 07` during L2CAP and `Team 3` during GATT traffic. Both scans
used the same Intel AX210 adapter as the controlling session. Reports stopped
during off windows. Closing L2CAP with a label active and reopening it left
the probe off. The test did not require pairing or enable the robot.

The timing runs below used one continuous connection per row with discovery
off. Durations are per window. All times are milliseconds, shown off → on.

| Transport | Rounds | Seconds | Adjusted RTT median | Adjusted RTT p95 | Status interval p95 | Distinct echoes |
| --- | ---: | ---: | --- | --- | --- | --- |
| L2CAP | 4 | 12 | 22.94 → 20.75 | 30.95 → 32.40 | 31.00 → 31.02 | 2177 → 1810 |
| L2CAP | 10 | 4.73 | 23.59 → 23.23 | 31.31 → 33.51 | 31.02 → 31.03 | 2047 → 2045 |
| GATT | 6 | 4.73 | 21.74 → 22.90 | 28.96 → 34.70 | 31.95 → 31.07 | 1183 → 1182 |

All three comparisons sustained approximately 50 status packets per second,
with no missing status sequence numbers inside the measurement windows.
The 95th percentile of adjusted round-trip time was higher with advertising
in each comparison. The difference in distinct echoes in the first L2CAP run
did not repeat in the second. These measurements are specific to one Beta
and Linux adapter. Production hardware and a separate receiving computer
were outside the scope of this test.

## Standard XRP Beta firmware at a one-second advertising interval

With discovery off, a separate GATT run received 2,843 status packets without
a sequence gap. Adjusted round-trip time had a median of 20.59 ms and a 95th
percentile of 31.40 ms. This run used the same Linux adapter and board. It did
not include a simultaneous advertising-off comparison.
