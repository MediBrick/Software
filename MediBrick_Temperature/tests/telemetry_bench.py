import os
import re
import subprocess
import time
import serial

usb_port = os.environ.get("MEDIBRICK_USB_PORT", "/dev/ttyACM0")

import ble_session as module
Session, service_events = module.Session, module.service_events
ble = Session()
usb = None
snapshot = None
if subprocess.run(["fuser", "-s", usb_port], check=False).returncode == 1:
    usb = serial.Serial(usb_port, 500000, timeout=0, exclusive=True)
else:
    print("The USB port is in use. Measuring BLE independently.", flush=True)

pattern = re.compile(r" *(?:nan|-?\d+(?:\.\d{2})?)(?:, *(?:nan|-?\d+(?:\.\d{2})?))* *")
def capture(command=None, seconds=1, *, command_link="BLE"):
    ble.records.clear()
    received = bytearray()
    if usb:
        usb.reset_input_buffer()
    if command:
        if command_link == "USB":
            usb.write(command + b"\r\n")
        else:
            ble.send(command + b"\r\n")
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        service_events(.01)
        if usb:
            received.extend(usb.read(usb.in_waiting))
    return {"BLE": bytes(ble.records).decode(errors="replace"),
            **({"USB": received.decode(errors="replace")} if usb else {})}

def inspect(data):
    headers = [line for line in data.splitlines() if line.startswith("[#] TEMPERATURE_FIELDS,")]
    samples = [line for line in data.splitlines() if pattern.fullmatch(line)]
    return headers, samples

def expected_for_mode(mode, count):
    group, unit = {"1": ("thermistor", "ohm"), "2": ("thermistor", "degC"),
                   "3": ("bridge_diff", "mV"), "4": ("adc", "mV")}[mode]
    return "[#] TEMPERATURE_FIELDS," + ",".join(f"{group}_{i}_{unit}" for i in range(1, count + 1))

def verify_header_queries(mode, count):
    for issuing_link in (("BLE", "USB") if usb else ("BLE",)):
        for name, data in capture(b"H", .65, command_link=issuing_link).items():
            headers, _ = inspect(data)
            expected = [expected_for_mode(mode, count)] if name == issuing_link else []
            assert headers == expected, (issuing_link, name, headers)

try:
    status = ble.query(b"s", b"Steinhart-Hart", 12)
    links = re.search(r"Continuous data display: (ON|OFF) \| USB: (ON|OFF) \| BLE: (ON|OFF)", status)
    rate = re.search(r"Output rate\s*:\s*(\d+) Hz", status)
    count = re.search(r"ADC channels\s*:\s*(\d+)", status)
    decimation = re.search(r"Telemetry\s*:\s*Lsa(\d+), Lba(\d+)", status)
    mode = re.search(r"^\[#\] m([1-4]):", ble.query(b"m", b"running"), re.M)
    if not all((links, rate, count, mode, decimation)):
        raise RuntimeError(f"Could not read the uploaded firmware settings: {status}")
    if links[1] != "OFF":
        raise RuntimeError("Telemetry was already active; left the session settings alone")
    snapshot = links.groups(), mode[1], decimation.groups()
    f, c = int(rate[1]), int(count[1])
    ble.query(b"m2", b"temperature", .3)
    ble.query(b"Lsa1", b"Lsa1", .3)
    ble.query(b"Lba1", b"Lba1", .3)
    verify_header_queries("2", c // 2)
    initial = capture(b"zA" if usb else b"zB", 1.65)
    fast_counts = {}
    for name, data in initial.items():
        headers, rows = inspect(data)
        assert not headers, (name, headers)
        assert all(len(row.split(",")) == c // 2 for row in rows)
        fast_counts[name] = len(rows)
        print(f"{name}: {len(rows)} header-free rows in 1.65 s at factor 1", flush=True)

    ble.query(b"Lba5", b"Lba5", .4)
    for name, data in capture(seconds=1.65).items():
        _, rows = inspect(data)
        factor = 5 if name == "BLE" else 1
        assert abs(len(rows) - f * 1.65 / factor) <= (3 if factor == 5 else 6), (name, len(rows), data[:250])
        assert abs(fast_counts[name] - f * 1.65) <= 6, (name, fast_counts[name], f)
        print(f"{name}: {len(rows)} rows in 1.65 s with only BLE decimated", flush=True)
    if usb:
        ble.query(b"Lba1", b"Lba1", .4)
        ble.query(b"Lsa5", b"Lsa5", .4)
        for name, data in capture(seconds=1.65).items():
            _, rows = inspect(data)
            factor = 5 if name == "USB" else 1
            assert abs(len(rows) - f * 1.65 / factor) <= (3 if factor == 5 else 6), (name, len(rows), data[:250])
            print(f"{name}: {len(rows)} rows in 1.65 s with only USB decimated", flush=True)
    after = ble.query(b"s", b"ADC rate", .65)
    assert re.search(r"Output rate\s*:\s*(\d+) Hz", after)[1] == str(f)
    baseline_bin = re.search(r"Bin size\s*:\s*(\d+) samples averaged \(n\), ADC rate (\d+) Hz", status)
    assert baseline_bin and re.search(r"Bin size\s*:\s*(\d+) samples averaged \(n\), ADC rate (\d+) Hz", after).groups() == baseline_bin.groups()
    print(f"Acquisition stayed at {f} Hz, bin {baseline_bin[1]}, ADC {baseline_bin[2]} Hz.", flush=True)
    for field_mode in ("1", "3", "4", "2"):
        command = b"m" + field_mode.encode()
        fields = c if field_mode == "4" else c // 2
        for name, data in capture(command, .6).items():
            headers, rows = inspect(data)
            assert not headers, (name, command, headers)
            assert rows and len(rows[-1].split(",")) == fields, (name, command, rows)
            print(f"{name}: {command.decode()} has {fields} value fields without an automatic header", flush=True)
        verify_header_queries(field_mode, fields)
finally:
    try:
        if snapshot:
            (report, was_usb, was_ble), restore_mode, (usb_factor, ble_factor) = snapshot
            ble.query(b"za", b"OFF", .4)
            ble.query(b"m" + restore_mode.encode(), b"Output", .45)
            ble.query(b"Lsa" + usb_factor.encode(), b"Lsa", .4)
            ble.query(b"Lba" + ble_factor.encode(), b"Lba", .4)
            restore_links = {("ON", "ON"): b"zA", ("ON", "OFF"): b"zS", ("OFF", "ON"): b"zB"}.get((was_usb, was_ble))
            if restore_links:
                ble.query(restore_links, b"Continuous", .4)
                ble.query(b"z", b"OFF", .4)
            print("Restored the original volatile telemetry settings. Saved profiles were untouched.", flush=True)
    finally:
        ble.close()
        if usb:
            usb.close()
