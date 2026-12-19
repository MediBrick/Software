import os
import re
import time

import dbus
from dbus.mainloop.glib import DBusGMainLoop
from gi.repository import GLib

DBusGMainLoop(set_as_default=True)
bus = dbus.SystemBus()
context = GLib.MainContext.default()
manager = dbus.Interface(bus.get_object("org.bluez", "/"), "org.freedesktop.DBus.ObjectManager")
device_interface = "org.bluez.Device1"
characteristic_interface = "org.bluez.GattCharacteristic1"
property_interface = "org.freedesktop.DBus.Properties"
adapter_interface = "org.bluez.Adapter1"
rx_uuid = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
tx_uuid = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
device_address = os.environ.get("MEDIBRICK_BLE_ADDRESS", "3C:DC:75:84:08:32")
if not re.fullmatch(r"(?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}", device_address):
    raise ValueError("MEDIBRICK_BLE_ADDRESS must be a colon-separated Bluetooth MAC address")
device_suffix = "/dev_" + device_address.upper().replace(":", "_")
gatt_timeout = 12
discovery_timeout = 30

def proxy(path, interface):
    return dbus.Interface(bus.get_object("org.bluez", path), interface)

def service_events(seconds):
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        while context.pending():
            context.iteration(False)
        time.sleep(.006)

def get_device(objects):
    return next((path for path, interfaces in objects.items()
                 if path.endswith(device_suffix) and device_interface in interfaces), None)

def connect():
    objects = manager.GetManagedObjects()
    device = get_device(objects)
    if not device:
        adapter_path = next(path for path, interfaces in objects.items()
                            if interfaces.get(adapter_interface, {}).get("Powered"))
        adapter = proxy(adapter_path, adapter_interface)
        adapter.SetDiscoveryFilter({"Transport": "le"}, timeout=5)
        adapter.StartDiscovery(timeout=5)
        try:
            deadline = time.monotonic() + 15
            while not device and time.monotonic() < deadline:
                service_events(.15)
                objects = manager.GetManagedObjects()
                device = get_device(objects)
        finally:
            adapter.StopDiscovery(timeout=5)
    if not device:
        raise RuntimeError("ESP32-C5 advertisement unavailable")
    if not objects[device][device_interface]["Connected"]:
        try:
            proxy(device, device_interface).Connect(timeout=12)
        except dbus.DBusException as error:
            if error.get_dbus_name() != "org.bluez.Error.AlreadyConnected":
                raise RuntimeError(f"BlueZ Connect failed: {error}") from error
    until = time.monotonic() + discovery_timeout
    while time.monotonic() < until:
        objects = manager.GetManagedObjects()
        status = objects.get(device, {}).get(device_interface, {})
        paths = {interfaces.get(characteristic_interface, {}).get("UUID"): path
                 for path, interfaces in objects.items() if path.startswith(device + "/")}
        if status.get("Connected") and status.get("ServicesResolved") and rx_uuid in paths and tx_uuid in paths:
            return device, paths[rx_uuid], paths[tx_uuid]
        service_events(.1)
    raise RuntimeError(f"NUS unavailable (Connected={bool(status.get('Connected'))}, "
                       f"ServicesResolved={bool(status.get('ServicesResolved'))}, "
                       f"RX={rx_uuid in paths}, TX={tx_uuid in paths})")

class Session:
    def __init__(self):
        self.device, rx_path, self.tx_path = connect()
        self.rx = proxy(rx_path, characteristic_interface)
        self.tx = proxy(self.tx_path, characteristic_interface)
        self.records = bytearray()
        self.match = bus.add_signal_receiver(self.received,
            signal_name="PropertiesChanged", dbus_interface=property_interface, path=self.tx_path)
        try:
            self.tx.StartNotify(timeout=gatt_timeout)
        except dbus.DBusException as error:
            self.match.remove()
            raise RuntimeError(f"BlueZ StartNotify failed: {error}") from error
        service_events(.2)

    def received(self, interface, changed, invalidated):
        if interface == characteristic_interface and "Value" in changed:
            self.records.extend(changed["Value"])

    def send(self, data):
        self.rx.WriteValue(dbus.ByteArray(data), {"type": dbus.String("request")}, timeout=gatt_timeout)

    def query(self, command, wait_for=None, timeout=2):
        self.records.clear()
        self.send(command + b"\r\n")
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            service_events(.02)
            if wait_for and wait_for in self.records and self.records.endswith(b"\n"):
                break
        return self.records.decode(errors="replace")

    def close(self, disconnect=False):
        if disconnect:
            try:
                proxy(self.device, device_interface).Disconnect(timeout=5)
            finally:
                self.match.remove()
        else:
            try:
                self.tx.StopNotify(timeout=5)
            finally:
                self.match.remove()

def read_autostart(session):
    reply = session.query(b"A", b"autostart")
    match = re.search(r"^\[#\] A([01]): autostart", reply, flags=re.M)
    if not match:
        raise RuntimeError(f"No autostart status received: {reply!r}")
    return int(match.group(1))
