import argparse
import re
import sys
import time
import dbus

parser = argparse.ArgumentParser()
parser.add_argument("--reconnect-delay", type=float, default=.2,
                    help="Seconds to wait after the old connection closes (default: 0.2)")
args = parser.parse_args()
if not 0 <= args.reconnect_delay <= 30:
    parser.error("--reconnect-delay must be between 0 and 30 seconds")

import ble_session as m
Session, service_events = m.Session, m.service_events

def attached(phase):
    last = None
    until = time.monotonic() + m.discovery_timeout + m.gatt_timeout
    while time.monotonic() < until:
        try:
            return Session()
        except (RuntimeError, dbus.DBusException) as error:
            last = error
            service_events(.12)
    raise RuntimeError(f"{phase}: {last}")

objects = m.manager.GetManagedObjects()
existing = m.get_device(objects)
status = objects.get(existing, {}).get(m.device_interface, {})
if status.get("Connected") and not status.get("ServicesResolved"):
    m.proxy(existing, m.device_interface).Disconnect(timeout=5)
    service_events(.45)
session = attached("Initial BLE setup failed before sending help or changing settings")
restore = None
numeric = re.compile(r" *(?:nan|-?\d+(?:\.\d+)?)(?:, *(?:nan|-?\d+(?:\.\d+)?))* *")
try:
    settings = session.query(b"s", b"Steinhart-Hart", 12)
    links = re.search(r"Continuous data display: (ON|OFF) \| USB: (ON|OFF) \| BLE: (ON|OFF)", settings)
    decimation = re.search(r"Telemetry\s*:\s*Lsa(\d+), Lba(\d+)", settings)
    if not links or not decimation:
        raise RuntimeError(f"Initial BLE settings reply incomplete ({len(settings)} characters): {settings[-230:]!r}")
    if links[1] != "OFF":
        raise RuntimeError("Telemetry is already on. Stop reporting before starting the test.")
    restore = links.groups()[1:], decimation.groups()
    session.query(b"Lba5", b"Lba5", 6)
    header_reply = session.query(b"H", b"TEMPERATURE_FIELDS", 8)
    headers = [line for line in header_reply.splitlines() if line.startswith("[#] TEMPERATURE_FIELDS,")]
    if len(headers) != 1:
        raise RuntimeError(f"Expected one field header while reporting is off: {header_reply[:300]}")
    schema = headers[0]
    session.query(b"zB", timeout=.4)
    if b"TEMPERATURE_FIELDS" in session.records:
        raise RuntimeError("Starting BLE telemetry printed an unsolicited field header")
    session.records.clear()
    session.send(b"?\r\n")
    deadline = time.monotonic() + 3
    while b"MediBrick Temperature Firmware" not in session.records and time.monotonic() < deadline:
        if m.context.pending():
            m.context.iteration(False)
        else:
            time.sleep(.001)
    old = bytes(session.records)
    if b"MediBrick Temperature Firmware" not in old or b"restore them at boot." in old:
        raise RuntimeError(f"Could not interrupt an in-progress help reply ({len(old)} bytes)")
    print(f"Unsubscribed mid-help after {len(old)} received bytes.", flush=True)
    disconnect_seen = []
    def on_link_change(interface, changed, invalidated):
        if interface == m.device_interface and "Connected" in changed and not changed["Connected"]:
            disconnect_seen.append(True)
    link_match = m.bus.add_signal_receiver(on_link_change, signal_name="PropertiesChanged",
                                         dbus_interface=m.property_interface, path=session.device)
    try:
        try:
            session.tx.StopNotify(timeout=5)
        except dbus.DBusException as error:
            if error.get_dbus_name() not in ("org.bluez.Error.Failed", "org.freedesktop.DBus.Error.UnknownObject"):
                raise
        end = time.monotonic() + 5
        while not disconnect_seen and time.monotonic() < end:
            service_events(.025)
        if not disconnect_seen:
            raise RuntimeError("The old physical BLE connection did not close")
        while m.context.pending():
            m.context.iteration(False)
    finally:
        link_match.remove()
    print(f"Closed old BLE connection. {len(session.records)} old bytes arrived before it closed.", flush=True)
    session.match.remove()
    session = None
    service_events(args.reconnect_delay)
    resubscribe_at = time.monotonic()

    print(f"Reconnecting after {args.reconnect_delay:g}s.", flush=True)
    session = attached("BLE setup failed after the mid-help disconnect")
    print(f"BlueZ accepted StartNotify after {time.monotonic()-resubscribe_at:.2f}s.", flush=True)
    until = time.monotonic() + 8
    while session.records.count(b"\n") < 2 and time.monotonic() < until:
        service_events(.025)
    lines = bytes(session.records).decode(errors="replace").split("\n")[:-1]
    lines = [line.rstrip("\r") for line in lines]
    if len(lines) < 2 or any(not numeric.fullmatch(line) for line in lines):
        raise RuntimeError(f"Resubscribed data did not start with clean numeric rows: {len(lines)} lines; first={lines[:8]}; last={lines[-6:]}")
    sample_at = time.monotonic()
    reply = session.query(b"A", b"autostart", 8)
    if not re.search(r"^\[#\] A[01]: autostart", reply, re.M):
        raise RuntimeError(f"No fresh autostart reply: {reply[:500]}")
    if any(line.startswith("[#]") and not line.startswith(("[#] A0:", "[#] A1:"))
           for line in reply.splitlines()):
        raise RuntimeError(f"Old reply bytes in new session: {reply[:500]}")
    reply_elapsed = time.monotonic() - sample_at
    header_reply = session.query(b"H", b"TEMPERATURE_FIELDS", 8)
    assert [line for line in header_reply.splitlines() if line.startswith("[#] TEMPERATURE_FIELDS,")] == [schema], header_reply[:500]
    print(f"Output checks passed. {len(lines)} header-free rows after "
          f"{sample_at-resubscribe_at:.2f}s. A reply took {reply_elapsed:.2f}s. H returned the configured fields.", flush=True)
finally:
    if restore:
        links, (usb_factor, ble_factor) = restore
        restore_links = {("ON", "ON"): b"zA", ("ON", "OFF"): b"zS", ("OFF", "ON"): b"zB"}.get(links)
        commands = [b"za", b"Lba" + ble_factor.encode()]
        if restore_links:
            commands.extend((restore_links, b"z"))
        try:
            if session is None:
                session = attached("BLE setup failed during cleanup")
            for command in commands:
                session.query(command, timeout=.3)
            settings = session.query(b"s", b"Telemetry", 8)
            if (f"Continuous data display: OFF | USB: {links[0]} | BLE: {links[1]}" not in settings
                    or not re.search(rf"Telemetry\s*:\s*Lsa{usb_factor}, Lba{ble_factor}\b", settings)):
                raise RuntimeError("settings reply did not confirm restoration")
            print("Restored telemetry selection and decimation with reporting off.", flush=True)
        except (RuntimeError, dbus.DBusException) as error:
            sequence = ", ".join(command.decode() for command in commands)
            print(f"BLE cleanup could not confirm settings ({error}). Restore over USB by sending {sequence}, then check s.",
                  file=sys.stderr, flush=True)
    if session:
        try:
            session.close()
        except dbus.DBusException as error:
            print(f"StopNotify: {error}", flush=True)
