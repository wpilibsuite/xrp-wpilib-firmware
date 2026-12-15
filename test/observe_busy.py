#!/usr/bin/env python3
"""Observe XRP busy service data via BlueZ without opening a connection."""

import argparse
import time

import dbus
from dbus.mainloop.glib import DBusGMainLoop
from gi.repository import GLib

XRP = "7d2ea28a-f7bd-485d-9d6a-2c3f0b214a3f"


def observe(args):
    DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()
    loop = GLib.MainLoop()
    adapter = dbus.Interface(
        bus.get_object("org.bluez", "/org/bluez/" + args.adapter), "org.bluez.Adapter1"
    )
    received = 0

    def device(path, props):
        nonlocal received
        if not str(path).startswith("/org/bluez/" + args.adapter + "/dev_"):
            return
        data = bytes(props.get("ServiceData", {}).get(XRP, []))
        if not (5 <= len(data) <= 13 and data[0] == 1):
            return
        if any(c < 0x20 or c > 0x7E for c in data[5:]):
            return
        board = data[1:5].hex()
        label = data[5:].decode("ascii")
        if args.board and args.board.lower().replace("-", "") != board:
            return
        received += 1
        usage = f"in use by {label!r}" if label else "in use"
        print(f"{time.time():.3f} {board[:4]}-{board[4:]} {usage}", flush=True)

    def changed(interface, props, invalidated, path=None):
        if interface == "org.bluez.Device1":
            device(path, props)

    def added(path, interfaces):
        device(path, interfaces.get("org.bluez.Device1", {}))

    bus.add_signal_receiver(
        changed,
        signal_name="PropertiesChanged",
        dbus_interface="org.freedesktop.DBus.Properties",
        bus_name="org.bluez",
        path_keyword="path",
    )
    bus.add_signal_receiver(
        added,
        signal_name="InterfacesAdded",
        dbus_interface="org.freedesktop.DBus.ObjectManager",
        bus_name="org.bluez",
    )
    adapter.SetDiscoveryFilter(
        dbus.Dictionary(
            {"Transport": "le", "DuplicateData": dbus.Boolean(True)}, signature="sv"
        )
    )
    adapter.StartDiscovery()
    try:
        GLib.timeout_add_seconds(args.seconds, loop.quit)
        loop.run()
    finally:
        adapter.StopDiscovery()
    print(f"Received {received} fresh service data reports")
    return received


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--adapter", default="hci0")
    parser.add_argument("--board")
    parser.add_argument("--seconds", type=int, default=30)
    raise SystemExit(0 if observe(parser.parse_args()) else 1)
