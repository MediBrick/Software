import os
import re
import subprocess
import time
import serial

usb_port = os.environ.get("MEDIBRICK_USB_PORT", "/dev/ttyACM0")

import ble_session as m
if subprocess.run(["fuser", "-s", usb_port], check=False).returncode == 0:
    raise SystemExit("USB already in use; left the terminal connection alone.")
port = serial.Serial(port=None,baudrate=500000,timeout=0,exclusive=True)
port.port=usb_port
port.dtr=True
port.rts=False
session=m.Session()
restore_level=None
restore_name=None
with port:
    def capture(command, source="BLE", seconds=.22):
        m.service_events(.016)
        port.reset_input_buffer()
        session.records.clear()
        payload=command+b"\r\n"
        session.send(payload) if source=="BLE" else port.write(payload)
        end=time.monotonic()+seconds
        usb=bytearray()
        while time.monotonic()<end:
            m.service_events(.01)
            usb.extend(port.read(port.in_waiting))
        return {"BLE":session.records.decode(errors="replace"),"USB":usb.decode(errors="replace")}
    try:
        initial=capture(b"s")
        severity=re.search(r"Log level\s*:\s*([0-5])",initial["BLE"])
        autostart=re.search(r"Autostart\s*:\s*A([01])",initial["BLE"])
        name=re.search(r"name (.*?) \(Lbn\), mode",initial["BLE"])
        if not all((severity,autostart,name)):
            raise RuntimeError("Cannot read current settings")
        restore_level=severity[1].encode()
        restore_name=name[1].encode()
        capture(b"l5")
        for source,other in (("BLE","USB"),("USB","BLE")):
            for command, marker in ((b"?", "Save settings with Ps to restore them at boot."),
                                    (b"i","Temperature Firmware"),
                                    (b"Lbs","BLESerial Stats:")):
                data=capture(command,source)
                assert marker in data[source] and marker not in data[other], (command,source,data)
        print("At l5, complete help, i, and Lbs replies reached only the issuing USB or BLE link.",flush=True)
        for severity in (2,3):
            capture(f"l{severity}".encode())
            for source,other in (("BLE","USB"),("USB","BLE")):
                data=capture(b"A"+autostart[1].encode(),source)
                assert not data[source] and not data[other], data
                rejected=capture(b"Qq",source)
                assert "[ERROR] Unknown command" in rejected[source] and "[ERROR] Unknown command" not in rejected[other], rejected
        print("At l2 and l3, successful setters were silent and errors reached only their issuing link.",flush=True)
        capture(b"l1")
        candidate=b"12345678901234567890123456789"
        result=capture(b"Lbn"+candidate)
        assert "[WARN] BLE name shortened to '123456789012345678901'" in result["BLE"], result
        data=capture(b"s")
        assert "name 123456789012345678901 (Lbn)" in data["BLE"],data
        print("Lbn warned and kept exactly the first 21 characters on the flashed board.",flush=True)
    finally:
        if restore_name is not None:
            capture(b"Lbn"+restore_name)
        if restore_level is not None:
            capture(b"l"+restore_level)
            print("Restored live BLE name and log level; saved profiles were untouched.",flush=True)
        session.close()
