#!/usr/bin/env python3
"""Run a disabled-only Bluetooth A/B test against the opt-in XRP probe on Linux."""

import argparse
from contextlib import contextmanager
import ctypes
import errno
import math
import select
import socket
import statistics
import struct
import time

PROBE = b"XP\x00\x10\x00"
RESULT = b"XP\x00\x20\x00"
PERIOD = 0.02


@contextmanager
def connect_l2cap(address, random, local_address, psm):
    """Use sockaddr_l2 to select the LE address type, including on older Python."""
    libc = ctypes.CDLL(None, use_errno=True)
    with socket.socket(
        socket.AF_BLUETOOTH, socket.SOCK_SEQPACKET, socket.BTPROTO_L2CAP
    ) as sock:
        sock.setsockopt(274, 4, b"\x01\x00")  # BT_SECURITY_LOW
        local = struct.pack(
            "=HH6sHBx",
            socket.AF_BLUETOOTH,
            0,
            bytes.fromhex(local_address.replace(":", ""))[::-1],
            0,
            1,
        )
        addr = bytes.fromhex(address.replace(":", ""))[::-1]
        if len(addr) != 6:
            raise ValueError("expected a six-byte Bluetooth address")
        remote = struct.pack("=H", socket.AF_BLUETOOTH) + struct.pack(
            "<H6sHBx", psm, addr, 0, 2 if random else 1
        )
        sock.setblocking(False)
        if libc.bind(sock.fileno(), local, len(local)) < 0:
            raise OSError(ctypes.get_errno(), "BLE bind failed")
        if libc.connect(sock.fileno(), remote, len(remote)) < 0:
            if ctypes.get_errno() != errno.EINPROGRESS:
                raise OSError(ctypes.get_errno(), "BLE connect failed")
            if not select.select([], [sock], [], 8)[1]:
                raise TimeoutError("XRP connection timed out")
            error = sock.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
            if error:
                raise OSError(error, "XRP connection failed")
        yield sock


SERVICE = "org.bluez.GattService1"
CHAR = "org.bluez.GattCharacteristic1"
DEVICE = "org.bluez.Device1"


def uuid(suffix):
    return f"7d2ea28{suffix}-f7bd-485d-9d6a-2c3f0b214a3f"


def unique(paths, role):
    matches = list(paths)
    if len(matches) != 1:
        raise ValueError(f"Expected one {role}, found {len(matches)}")
    return matches[0]


def resolve(objects, path):
    service = unique(
        (
            key
            for key, obj in objects.items()
            if obj.get(SERVICE, {}).get("Device") == path
            and obj[SERVICE]["UUID"].lower() == uuid("a")
            and obj[SERVICE]["Primary"]
        ),
        "XRP service",
    )

    def characteristic(suffix, flag):
        return unique(
            (
                key
                for key, obj in objects.items()
                if obj.get(CHAR, {}).get("Service") == service
                and obj[CHAR]["UUID"].lower() == uuid(suffix)
                and flag in obj[CHAR]["Flags"]
            ),
            f"{flag} characteristic {uuid(suffix)}",
        )

    return characteristic


def read_psm(characteristic, options):
    data = bytes(characteristic.ReadValue(options, timeout=5))
    value = int.from_bytes(data, "little")
    if len(data) != 2 or not 0x80 <= value <= 0xFF:
        raise ValueError(f"Invalid XRP SPSM {data.hex()}")
    return value


@contextmanager
def session(device, props):
    if props.Get(DEVICE, "Connected"):
        raise RuntimeError("Already connected. Disconnect the other client first.")
    device.Connect(timeout=12)
    try:
        until = time.monotonic() + 9
        while not props.Get(DEVICE, "ServicesResolved"):
            if not props.Get(DEVICE, "Connected"):
                raise ConnectionError("Disconnected during discovery")
            if time.monotonic() > until:
                raise TimeoutError("GATT discovery timeout")
            time.sleep(0.05)
        yield
    finally:
        if props.Get(DEVICE, "Connected"):
            device.Disconnect(timeout=5)


@contextmanager
def connect(args):
    """Keep the dedicated board connected through resolution and packet I/O."""
    import dbus

    bus = dbus.SystemBus()

    def interface(path, name):
        return dbus.Interface(bus.get_object("org.bluez", path), name)

    adapter = f"/org/bluez/{args.adapter}"
    manager = interface("/", "org.freedesktop.DBus.ObjectManager")
    objects = manager.GetManagedObjects()
    local = objects[adapter]["org.bluez.Adapter1"]["Address"]
    path = unique(
        (
            key
            for key, obj in objects.items()
            if obj.get(DEVICE, {}).get("Adapter") == adapter
            and obj[DEVICE]["Address"].upper() == args.address.upper()
            and obj[DEVICE]["AddressType"] == ("random" if args.random else "public")
        ),
        "matching XRP device (scan first)",
    )
    props = interface(path, "org.freedesktop.DBus.Properties")
    options = dbus.Dictionary(signature="sv")
    with session(interface(path, DEVICE), props):
        lookup = resolve(manager.GetManagedObjects(), path)

        def get(suffix, flag):
            return interface(lookup(suffix, flag), CHAR)

        if not args.gatt:
            psm = read_psm(get("d", "read"), options)
            print(f"Read SPSM {psm:#06x}", flush=True)
            if args.discover:
                yield None
                return
            if not all(props.Get(DEVICE, k) for k in ("Connected", "ServicesResolved")):
                raise ConnectionError("XRP link lost after read")
            with connect_l2cap(args.address, args.random, local, psm) as sock:
                yield sock, sock
            return
        write = get("b", "write-without-response")
        read = get("c", "notify")
        notify, mtu = read.AcquireNotify(options)
        with socket.socket(fileno=notify.take()) as rx:
            if mtu < 95:
                raise ValueError(f"ATT MTU {mtu} is too small for full XRP status")
            handle, _ = write.AcquireWrite(options)
            with socket.socket(fileno=handle.take()) as tx:
                yield tx, rx


def run(tx, rx, args):
    """Measure first status echo per control, subtracting time spent on the XRP."""
    seq = 0
    sent = {}
    times = {False: [], True: []}
    counts = {False: 0, True: 0}
    gaps = {False: [], True: []}
    skipped = {False: 0, True: 0}
    statuses = {False: 0, True: 0}

    def sample(seconds, measuring=None, query=False):
        nonlocal seq
        last_status = None
        start = deadline = next_query = time.monotonic()
        while (now := time.monotonic()) < start + seconds:
            if now >= deadline:
                control = struct.pack(">HBH", seq, 0, 0x1FF) + bytes(14)
                tx.sendall(control)
                sent[seq] = (now, measuring)
                if measuring is not None:
                    counts[measuring] += 1
                seq = (seq + 1) & 0xFFFF
                deadline = max(deadline + PERIOD, now + 0.001)
                if query and now >= next_query:
                    tx.sendall(PROBE + b"\x02")
                    next_query = now + 0.15
            wait = max(0, deadline - time.monotonic())
            if not select.select([rx], [], [], wait)[0]:
                continue
            data = rx.recv(512)
            received = time.monotonic()
            if not data:
                raise ConnectionError("XRP disconnected")
            if data.startswith(RESULT) and len(data) == 15:
                if query:
                    return data[5:]
                continue
            if len(data) < 9 or data[2] != 0:
                raise ValueError("invalid or enabled status")
            if measuring is not None:
                status_seq = int.from_bytes(data[:2], "big")
                statuses[measuring] += 1
                if last_status:
                    gaps[measuring].append((received - last_status[1]) * 1000)
                    skipped[measuring] += (status_seq - last_status[0] - 1) & 0xFFFF
                last_status = status_seq, received
            mask = int.from_bytes(data[3:5], "big")
            if mask & 0x800:
                offset = len(data) - (9 if mask & 0x1000 else 4)
                echo, age = struct.unpack_from(">HH", data, offset)
                item = sent.pop(echo, None)
                if item and item[1] is not None and age != 0xFFFF:
                    times[item[1]].append((received - item[0]) * 1000 - age / 100)
        if query:
            raise TimeoutError("No probe reply. Check the firmware target.")

    sample(0.5)
    info = sample(2, query=True)
    board = info[6:].hex()
    print(
        f"board={board} HCI status={info[0]:#04x} LE states[2]={info[1]:#04x} "
        f"bit20={bool(info[1] & 16)} bit21={bool(info[1] & 32)}",
        flush=True,
    )
    if args.board and args.board.lower().replace("-", "") != board:
        raise ValueError("board ID mismatch")
    if info[0] or not info[1] & 0x30:
        raise RuntimeError("The controller did not report bit 20 or 21")
    try:
        for i in range(args.rounds * 2):
            busy = i % 2 == 1
            tx.sendall(
                PROBE + (b"\x01" + args.label.encode("ascii") if busy else b"\0")
            )
            sample(0.5)
            status = sample(2, query=True)
            print(
                f"phase={i+1} advertising={status[2]} params/data/enable="
                f"{status[3:6].hex()} time={time.time():.3f}",
                flush=True,
            )
            if status[2] != busy or (busy and any(status[3:6])):
                raise RuntimeError(
                    "Controller did not accept advertising configuration"
                )
            before = len(times[busy])
            sample(args.seconds, busy)
            phase = times[busy][before:]
            if phase:
                print(
                    f"  {len(phase)} echoes, median {statistics.median(phase):.2f} ms",
                    flush=True,
                )
        sample(0.2)
    finally:
        tx.sendall(PROBE + b"\0")
    for busy, values in times.items():
        if not values:
            raise RuntimeError("No matched timing echoes")
        values.sort()
        p95 = values[math.ceil(len(values) * 0.95) - 1]
        delays = sorted(gaps[busy])
        if delays:
            print(
                f"advertising={busy} statuses={statuses[busy]} "
                f"sequence gaps={skipped[busy]} "
                f"interval ms p95={delays[math.ceil(0.95 * len(delays))-1]:.2f} "
                f"max={max(delays):.2f}"
            )
        print(
            f"advertising={busy} echoed={len(values)}/{counts[busy]} "
            f"adjusted RTT ms median={statistics.median(values):.2f} "
            f"p95={p95:.2f} max={max(values):.2f}"
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("address")
    transport = parser.add_mutually_exclusive_group()
    transport.add_argument("--discover", action="store_true", help="Read SPSM only")
    parser.add_argument("--random", action="store_true", help="L2CAP random address")
    transport.add_argument(
        "--gatt", action="store_true", help="Use BlueZ GATT instead of L2CAP"
    )
    parser.add_argument("--adapter", default="hci0", help="BlueZ adapter")
    parser.add_argument("--board", help="Expected board ID, e.g. a1b2-c3d4")
    parser.add_argument("--label", default="Table 07")
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--seconds", type=float, default=10)
    args = parser.parse_args()
    if (
        not args.label.isascii()
        or not args.label.isprintable()
        or not 1 <= len(args.label) <= 8
    ):
        parser.error("label must be 1 to 8 printable ASCII characters")
    if args.rounds < 1 or not 0 < args.seconds <= 300:
        parser.error(
            "each phase must be 0 to 300 seconds long and at least one round is required"
        )
    with connect(args) as sockets:
        if sockets:
            run(*sockets, args)
