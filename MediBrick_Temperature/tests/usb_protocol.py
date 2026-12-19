import os
import re
import subprocess
import time

import serial

usb_port = os.environ.get("MEDIBRICK_USB_PORT", "/dev/ttyACM0")

if subprocess.run(["fuser", "-s", usb_port], check=False).returncode == 0:
    raise SystemExit("USB port in use")
port = serial.Serial(port=None, baudrate=500000, timeout=.025, write_timeout=.4, exclusive=True)
port.port = usb_port
port.dtr = True
port.rts = False

def capture(command):
    port.reset_input_buffer()
    port.write(command + b"\r\n")
    until = time.monotonic() + .38
    received = bytearray()
    while time.monotonic() < until:
        received.extend(port.read(512))
    return received.decode(errors="replace")

with port:
    time.sleep(.25)
    initial = capture(b"s")
    level = re.search(r"Log level\s*:\s*([0-5])", initial)
    autostart = re.search(r"Autostart\s*:\s*A([01])", initial)
    name = re.search(r"name (.*?) \(Lbn\), mode", initial)
    assert level and autostart and name and "Continuous data display: OFF | USB: ON | BLE: OFF" in initial, initial
    print("USB selected, telemetry off, decimation factors:",
          re.search(r"Telemetry\s*:\s*(Lsa\d+, Lba\d+)", initial)[1], flush=True)
    try:
        capture(b"l5")
        for command, marker in ((b"?", "Save settings with Ps to restore them at boot."),
                                (b"i", "Temperature Firmware"), (b"Lbs", "BLESerial Stats:"),
                                (b"s", "Commands to reapply"), (b"Ts", "[#] Ts:"),
                                (b"Lss", "[#]   USB:"), (b"Lsr", "[#] Lsr:"),
                                (b"Lbr", "[#] Lbr:"), (b"Lsu", "[#] Lsu:"),
                                (b"Lbu", "[#] Lbu:"), (b"Lsa", "[#] Lsa"), (b"Lba", "[#] Lba")):
            response = capture(command)
            assert marker in response, (command, response)
        response = capture(b"T")
        assert re.search(r"^\[#\] T\d*:", response, re.M), response
        for severity in (2, 3):
            capture(f"l{severity}".encode())
            response = capture(b"A" + autostart[1].encode())
            assert not response, response
            response = capture(b"Qq")
            assert "[ERROR] Unknown command" in response, response
        print("USB PASS: queries at l5, setter silence and errors at l2/l3.", flush=True)
        capture(b"l1")
        response = capture(b"Lbn12345678901234567890123456789")
        assert "[WARN] BLE name shortened to '123456789012345678901'" in response, response
        assert "name 123456789012345678901 (Lbn)" in capture(b"s")
        print("USB PASS: Lbn warns and keeps the first 21 characters.", flush=True)
    finally:
        capture(b"Lbn" + name[1].encode())
        capture(b"l" + level[1].encode())
        restored = capture(b"s")
        assert f"name {name[1]} (Lbn), mode" in restored and re.search(rf"Log level\s*:\s*{level[1]}", restored), restored
        print("Restored and verified live name and log level.", flush=True)
