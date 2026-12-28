## TaskList Hardware Modifications

###  Logic Level Shifter

**Isolate the 5 V I²C branch when its rail is off.** Replace Q2/Q3 with a powered-off-high-impedance I²C translator such as the TCA9517A, with the Feather and 3.3 V ELVH on side A and the boosted devices on side B. Enable the translator once the 5 V rail is stable. Add test pads for SDA and SCL on both sides. [TCA9517A datasheet](https://www.ti.com/lit/ds/symlink/tca9517a.pdf)

### Improve decoupling

- Move C4, the 2.2 µF output ceramic, closer to U1’s VOUT and power-ground return
- Add local supply bypass (0.1 µF, 16 V, X7R ceramic capacitor) at the ELVH sockets. On the existing PCB, you can tack it directly across pads 1 and 2 on the underside.

[TI boost layout guidance](https://www.ti.com/lit/ds/symlink/tps61090.pdf#page=19)

### Spirometer Heater

The heater shoudl switch on/off separately from the boost. That lets the 5 V rail come up before I²C initialization while the heater stays off during idle and runs only when condensation control is needed.

with improved logic level shifter this would become unnecessary.

### Verify the pull-ups on the assembled harness

Keep 100 kHz for diagnosis and scope both sides before changing the 10 kΩ pull-ups. At 400 kHz, the rise-time limit is **300 ns**, and the Feather and OLED pull-ups contribute in parallel.

- Reduce 5V side to 4.7kOhm on R9, R11 if edges are slow on SCL and SDA
- Optional R1, R10

[TI I²C pull-up sizing](https://www.ti.com/lit/an/slva689/slva689.pdf)

### Reduce deep-sleep current

The assembled board drew **3.7 mA** from the battery in deep sleep. The digital ELVH at U2 stays on the Feather's 3.3 V rail and is rated at **3.1 mA typical**. The blue 3.3 V indicator D3 also stays powered through its 1 kΩ series resistor R12. [ELVH datasheet](https://www.allsensors.com/hubfs/Product-Data-Sheets/DS-0376.pdf#page=6)

Switch off ELVH

| Function | Part | Wiring |
|---|---|---|
| Switch sensor power | **TPS22918**, SOT-23-6 | Connect `VIN` to always-on 3.3 V and `VOUT` to the ELVH supply. `ON` is active high. Tie `QOD` to `VOUT` to discharge the sensor rail at shutdown. TI specifies **0.5 µA typical shutdown current**. ([ti.com][1]) |
| Disconnect SDA and SCL | **TS5A23166**, dual bidirectional SPST | Power it from **always-on 3.3 V**. Put one channel in series with SDA and the other with SCL. Tie `IN1` and `IN2` together to a second ESP32 GPIO. The switch has **0.5 nA typical off-state leakage per terminal** at the datasheet’s 25 °C test conditions. ([ti.com][2]) |

[1]: https://www.ti.com/lit/ds/symlink/tps22918.pdf?ref_url=https%253A%252F%252Fwww.ti.com%252Fproduct%252Fde-de%252FTPS22918&ts=1777027593489&utm_source=chatgpt.com#page=3 "TPS22918 5.5-V, 2-A, 52-mΩ On-Resistance Load	 Switch datasheet (Rev. C)"

[2]: https://www.ti.com/lit/ds/symlink/ts5a23166.pdf?ref_url=https%253A%252F%252Fwww.google.com%252F&ts=1778208822130&utm_source=chatgpt.com#page=6 "TS5A23166 0.9-Ω Dual-SPST Analog Switch	 5-V and 3.3-V 2-Channel Analog Switch datasheet (Rev. J)"
