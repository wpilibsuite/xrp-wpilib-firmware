# WPILib HAL Simulation - XRP Edition
## Introduction
This repository contains a reference implementation of a [XRP robot](https://www.sparkfun.com/products/22230) that can be controlled via the WPILib XRP extension.

This firmware requires the Bluetooth-capable `halsim_xrp` client from the `xrp-bt` branch of allwpilib. The simulator's **XRP Bluetooth** window discovers and connects to the robot. [Matching WPILib client and protocol documentation](https://github.com/PeterJohnson/allwpilib/tree/xrp-bt/simulation/halsim_xrp)

## Documentation
For general XRP setup and robot programming, see the [WPILib XRP documentation](https://docs.wpilib.org/en/latest/docs/xrp-robot/index.html).

## Installation and Usage

### Firmware installation and upgrades
To install the latest firmware on your XRP, do the following:

* Build the Bluetooth firmware with `pio run -e xrp_prod` for the production board or `pio run -e xrp_beta` for the beta board. The UF2 file is at `.pio/build/<environment>/firmware.uf2`.
* Plug the XRP into your computer with a USB cable. You should see a red power LED that lights up.
* While holding the BOOTSEL button (the white button on the green Pico W, near the USB connector), quickly press the reset button (middle left side of the XRP board), and then release the BOOTSEL button
* The board will temporariloy disconnect from your computer, and then reconnect as a USB storage device named "RPI-RP2"
  * If this drive does not appear, you can also try unplugging the XRP from your computer, holding the BOOTSEL button down, reconnecting the XRP to your computer and then releasing the BOOTSEL button.
* Drag the UF2 firmware file into the "RPI-RP2" drive, and it will automatically update the firmware
* Once complete, the "RPI-RP2" device will disconnect, and the board should automatically reconnect as a serial device running the WPILib firmware
* At this point, you can disconnect the XRP board from your computer and run it off battery power

### Basic usage
The firmware provides a custom Bluetooth packet endpoint for the WPILib Simulation layer that allows WPILib robot programs to interact with real hardware on the XRP.

Upon boot up, the following will happen:
* The IMU will calibrate itself. This lasts approximately 3-5 seconds, and will be indicated by the green LED rapidly blinking.
* The Bluetooth LE transport will start advertising
  * By default, the device name will have the form "WPIXRP-AAAA-BBBB" where "AAAA-BBBB" are hexadecimal digits representing the unique ID of a particular XRP board
  * The device name can be customized with the Bluetooth configuration in `/config.ini`; the firmware always advertises names with the `WPIXRP-` prefix
  * When idle, the primary advertisement includes the complete Bluetooth device name
  * When idle, the scan response includes the WPILib XRP GATT service UUID `7d2ea28a-f7bd-485d-9d6a-2c3f0b214a3f`
  * The optional high-performance packet channel uses LE L2CAP Credit-Based Mode with a GATT-discovered SPSM

For ideal use, the XRP should be placed on a flat surface prior to power up, and if necessary, users can hit the reset button to restart the firmware and IMU calibration process.

### Connect a computer

After calibration, leave the Driver Station disabled. Open **XRP Bluetooth**
in the simulator, click **Scan**, select the advertised XRP, and click
**Connect**. Use **Identify** to flash the board LED. The **USER** button
is available to robot code on DIO 0.

Optionally enter up to eight printable ASCII characters in **Computer label**.
Anyone nearby can read this label. Other computers scanning for XRPs see
**In use by Table 07** for the label `Table 07`, or **In use** if you leave it
blank. The simulator saves the label locally. The XRP forgets the label when
the control session ends. Click **Scan** again to refresh the device list.

Only one computer can connect at a time. Click **Disconnect** before switching
computers. Each new session needs a disabled control update before the XRP
will accept an enable command. Windows and macOS use GATT. Linux tries L2CAP
first and falls back to GATT.

**Anyone within Bluetooth range can connect to an available XRP, control it,
or rename it.** The firmware requires neither pairing nor encryption.

The Bluetooth name can also be found by connecting the XRP to a computer, navigating to the PICODISK removable drive and opening the `XRP-Status.txt` file. This file contains the firmware version, chip ID, Bluetooth name, and configuration information. It is checked at startup and rewritten only when its contents change. Live Bluetooth diagnostics are available over USB Serial at 115200 baud.

### Identify a Connected XRP

In the client's XRP Bluetooth window, press **Identify** to flash the onboard
LED for five seconds. The XRP can be disabled, and motor/servo commands and
sensor updates continue normally. The firmware times the flash locally, so it
finishes even if Bluetooth disconnects. It then restores the latest DIO 1 value
requested by the robot program. Pressing Identify again restarts the five seconds.
Both the client and firmware must support the identify command.

### Serial Diagnostics

USB Serial reports a connection/queue summary every five seconds, IMU timing
about every four seconds, and connection, enable/disable, and error events.
Control and status packets are counted without logging each packet.

Logs use a fixed 4 KiB RAM queue. The main loop drains at most 64 bytes per
iteration after control and watchdog processing, using only available USB space.
A busy USB interface or stalled reader does not make the logger wait. Messages
are dropped when the queue is full or in use, and messages longer than 767 bytes
are truncated. Repeated transport-send and encoder-overrun errors are limited
to one message per category per second. The five-second summary includes
`log_drop`, `log_supp`, and `log_trunc` counters for dropped, rate-limited, and
truncated messages. Logging does not write to flash.

### XRP Configuration
The firmware stores its persistent configuration in `/config.ini` on LittleFS. It is a plain text INI file so it can be edited by hand in a text editor. If the file is missing, invalid, or uses an older schema version, the firmware rewrites it with the default Bluetooth configuration template on boot.

The current configuration schema is version `2`:

```ini
# XRP firmware configuration
# Edit this file with a plain text editor, then restart the XRP.
# Lines starting with # or ; are comments.
# Inline comments are allowed after whitespace.

config_version = 2

[bluetooth]
# The firmware always advertises Bluetooth names with the WPIXRP- prefix.
# Use either a full WPIXRP- name or just the suffix after WPIXRP-.
# Suffix length: 1-19 printable ASCII characters.
# Default: WPIXRP-AAAA-BBBB
# deviceName = "WPIXRP-AAAA-BBBB"
```

`deviceName` in the `[bluetooth]` section controls the advertised Bluetooth name. Leave it commented out to use the generated default. To customize the name, uncomment the setting and change the value:

```ini
[bluetooth]
deviceName = "My-XRP"
```

The value may be either the full `WPIXRP-AAAA-BBBB` name or the `AAAA-BBBB` suffix; the firmware always enforces the `WPIXRP-` prefix. The suffix after `WPIXRP-` must be 1-19 printable ASCII characters. The generated `WPIXRP-AAAA-BBBB` name is used as the default and fallback value. Restart the XRP after changing this value.

### Bluetooth Transport
The firmware exposes two packet transports:

* GATT service UUID: `7d2ea28a-f7bd-485d-9d6a-2c3f0b214a3f`
  * Control characteristic UUID: `7d2ea28b-f7bd-485d-9d6a-2c3f0b214a3f`
  * Control property: `WRITE_WITHOUT_RESPONSE`
  * Status characteristic UUID: `7d2ea28c-f7bd-485d-9d6a-2c3f0b214a3f`
  * Status property: `NOTIFY`
* Read-only SPSM characteristic `7d2ea28d-f7bd-485d-9d6a-2c3f0b214a3f` returns two little-endian bytes in the dynamic range `0x0080`–`0x00ff`. The default remains `81 00` for compatibility with older clients. Read it afresh before every LE credit-based channel open, even on a retained link. Use packet GATT if it is missing (older firmware), invalid, unreadable (including registration failure), or the channel is refused. This metadata does not change packet byte order or start a control session.

While connected, controllers supporting simultaneous peripheral and
non-connectable advertising broadcast usage about once per second to limit
radio traffic. The primary advertisement contains a single 128-bit Service
Data field (AD type `0x21`). It carries the XRP service UUID in Bluetooth
byte order, version byte `1`, the last four board ID bytes in display order,
and zero to eight label bytes. No scan response is needed to see usage.
Where supported, a scan response also supplies the full Bluetooth name.
Controllers without simultaneous advertising continue to accept one connection
and resume advertising when disconnected.

Each GATT write value, GATT notification value, or L2CAP SDU contains exactly one WPILib XRP protocol packet. There is no additional length prefix inside the Bluetooth payload.

Each protocol packet starts with a 5-byte header:

```text
[seq:u16][ctrl:u8][fieldMask:u16][payload...]
```

All multi-byte values are big-endian. The payload contains each field selected by `fieldMask`, emitted in ascending bit order. Packets with unknown field bits or payload sizes that do not exactly match the selected fields are ignored.

Control packets sent to the XRP use these field bits:

| Bit | Field | Payload |
|-----|-------|---------|
| 0-3 | Motor 0-3 | `pwm:i16` |
| 4-7 | Servo 4-7 | `degrees:u8` |
| 8 | DIO 0-7 | `presentMask:u8`, `valueMask:u8` |
| 9 | Computer label | `length:u8`, followed by 0–8 printable ASCII bytes |
| 14 | Identify | No payload; must be the only field |
| 15 | Device name | `length:u8`, followed by `length` printable ASCII bytes |

Status packets sent by the XRP use these field bits:

| Bit | Field | Payload |
|-----|-------|---------|
| 0-3 | Encoder 0-3 | `count:i32`, `periodNumerator:u32` |
| 4 | DIO 0-7 | `presentMask:u8`, `valueMask:u8` |
| 5 | Gyro | `rateX:f32`, `rateY:f32`, `rateZ:f32`, `angleX:f32`, `angleY:f32`, `angleZ:f32` |
| 6 | Accel | `accelX:f32`, `accelY:f32`, `accelZ:f32` |
| 7-9 | Analog 0-2 | `value:u16` |
| 10 | Input voltage | `millivolts:u16` |
| 11 | Timing | `lastControlSeq:u16`, `controlRxAge10Us:u16` |
| 12 | Command ACK | `controlSeq:u16`, `controlFieldMask:u16`, `result:u8` |

Motor `pwm` values are clamped to `-255` to `255`, which maps directly to the XRP motor PWM magnitude plus direction. Servo `degrees` values are clamped to `0` to `180`, matching the integer degree value applied by the XRP servo library. DIO payload bits are channel-indexed; bit `n` in `presentMask` means DIO channel `n` is included, and bit `n` in `valueMask` is that channel's value. A device name control packet must use only bit 15; its payload may contain either the full `WPIXRP-` name or just the suffix. The firmware validates the name, writes it to `/config.ini`, and reboots so the new Bluetooth advertisement name is applied. The firmware sends command ACK status packets for 500 ms, with result `0` for success or `1` for rejection; rename ACKs temporarily replace sensor status packets, while identify ACKs are appended to normal sensor status. A successful rename disables outputs before saving and keeps them disabled until reboot. XRP status currently reports DIO 0, the user button. Analog values are scaled over `0` to `5 V`, where `0` is `0 V` and `65535` is `5 V`.

A computer label packet uses only bit 9 (`0x0200`) and the shared packet
sequence. Length zero clears the label. The firmware ignores the control
byte and sends no ACK. The packet leaves the outputs, watchdog, control
timing echo, and saved Bluetooth name unchanged.

An identify packet uses only bit 14 and no payload. Its `ctrl` byte is ignored;
it does not enable outputs, feed the watchdog, change the control timing echo,
or write to flash. It uses the same sequence ordering as other packets and is
acknowledged with control field mask `0x4000`. The LED alternates on/off every
250 ms for five seconds, starting on.

Encoder period uses a fixed denominator of `1000000`; `periodNumerator >> 1` is the period in microseconds, and the low bit is the direction bit (`1` for forward, `0` for reverse). A `periodNumerator` of `0xffffffff` indicates no valid period.

The XRP status `ctrl` byte is a copy of the most recent accepted control packet `ctrl` byte. The timing field's `lastControlSeq` echoes the most recent accepted motor/servo/DIO control packet sequence number (excluding label, rename, and identify commands), and `controlRxAge10Us * 10` is the number of microseconds between receiving that control packet and producing the status packet. A `controlRxAge10Us` value of `0xffff` indicates no control packet has been accepted yet or the age exceeded the representable range. Clients can use this echo with their local control-packet send timestamps to estimate application-level round-trip latency.

Control sequences use 16-bit modular ordering, accepting forward distances of 1–32767 and ignoring duplicates or stale packets. The 500 ms driver-station watchdog measures control age from Bluetooth receipt, including time in the receive queue. On expiration, the firmware disables outputs and resets sequence ordering once.

GATT clients must subscribe to status notifications before writing controls. Disconnecting the link, closing the controlling L2CAP channel, or unsubscribing the controlling GATT client ends the control session. Each new session requires a disabled update before enabling outputs. Closing an unused transport preserves the active transport's commands and sequence ordering.

After an L2CAP close with no GATT owner or packet subscription, firmware
requests physical disconnect after 300 ms of idle time. An SPSM read or
incoming channel can allow 150 ms for reopening, capped at 450 ms from
close. The firmware checks the deadline in the main loop. Allow additional
time for radio teardown and advertising when switching computers. During
idle retention the board sends neither busy nor connectable advertisements.
A reopened channel or GATT subscription restores busy reporting. Control
ownership ends immediately on controlling channel close. A returning
client must send a new disabled update even on the same physical link.

The firmware advertises a preferred connection interval of 7.5–15 ms and latency 0. The central device chooses the actual parameters. GATT clients subscribe through the status characteristic's client characteristic configuration descriptor (CCCD). WPILib requires an ATT MTU of at least 95 to receive a full 92-byte status packet with an Identify acknowledgement.

## Built-in IO Mapping

### Digital I/O Map
| DIO Port # | Function          |
|------------|-------------------|
| 0          | XRP User Button   |
| 1          | XRP Onboard LED   |
| 2          | RESERVED          |
| 3          | RESERVED          |
| 4          | Left Encoder A    |
| 5          | Left Encoder B    |
| 6          | Right Encoder A   |
| 7          | Right Encoder B   |
| 8          | Motor 3 Encoder A |
| 9          | Motor 3 Encoder B |
| 10         | Motor 4 Encoder A |
| 11         | Motor 4 Encoder B |

### Input Voltage

The firmware reads `BOARD_VIN_MEASURE` with the 12-bit ADC and sends board VIN
in millivolts in every sensor status packet. Both the
[beta](https://docs.sparkfun.com/SparkFun_XRP_Controller/assets/hardware_files/XRP_Controller_Beta.pdf)
and [production](https://docs.sparkfun.com/SparkFun_XRP_Controller/assets/hardware_files/SparkFun-XRP-Controller-Schematic.pdf)
boards use a 100 kΩ / 33 kΩ divider and a nominal 3.3 V ADC reference:
`VIN = ADC / 4095 * 3.3 * (100 + 33) / 33`.

The client displays this reading as **Input voltage** in **XRP Status** and maps
it to HAL battery voltage (`RobotController.getBatteryVoltage()` in Java or
`frc::RobotController::GetBatteryVoltage()` in C++). VIN is the supply after the
board power switch; it can come from USB or the battery. The reading requires
the board's VIN measurement jumper to be connected.

### Analog I/O Map
| Analog Port # | Function          |
|---------------|-------------------|
| 0             | Left Reflectance  |
| 1             | Right Reflectance |
| 2             | Rangefinder       |

NOTE: The analog I/O mapping assumes that the reflectance sensor and rangefinder are plugged into the XRP as directed in the setup instructions. All analog I/O channels return values in the range 0-5V.

#### Reflectance Sensors
The reflectance sensors return a value from 0.0V (white) to 5.0V (black).

#### Rangefinder
The maximum range of the rangefinder is 4m, and the minimum detectable range is 2cm. Any values outside of this range will cause the rangefinder to saturate and return the maximum value.

The rangefinder will return a value between 0.0V (min distance) to 5.0V (4m).

### Motor and Servo Map

Instead of pure PWM channels, the XRP uses SimDevices, specifically the `XRPMotor` and `XRPServo` devices. 

| Device  # | Device Type | Function    |
|-----------|-------------|-------------|
| 0         | XRPMotor    | Left Motor  |
| 1         | XRPMotor    | Right Motor |
| 2         | XRPMotor    | Motor 3     |
| 3         | XRPMotor    | Motor 4     |
| 4         | XRPServo    | Servo 1     |
| 5         | XRPServo    | Servo 2     |
