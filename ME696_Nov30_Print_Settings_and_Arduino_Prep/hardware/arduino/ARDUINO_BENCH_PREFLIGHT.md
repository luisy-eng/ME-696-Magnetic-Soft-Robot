# ME 696 — Arduino bench preflight (printer-independent)

**Goal today:** prove that the Arduino Uno can accept the controller firmware and respond to serial commands. **Do not attach servo power without a regulated external supply.**

## USB-only check — doable immediately

1. Install/open Arduino IDE on your Mac.
2. Connect the **Arduino Uno only** to your Mac by USB; leave all servo wires disconnected.
3. Open `hardware/arduino/servo_bench_test/servo_bench_test.ino`.
4. Choose **Board → Arduino Uno** and select the USB serial port.
5. Select **Verify**, then **Upload**.
6. Open **Serial Monitor**, baud rate **115200**, line ending **Newline** (or Both NL & CR).
7. Send `STATUS` and confirm that it prints `armed=0` (initially). Send `STOP` and confirm a stop message. Send `ARM`, `STATUS`, and `STOP` to verify parsing; **this does not move any motor** while nothing is connected.

**What success means:** the Arduino, USB upload and serial command parser work. This does NOT validate motor electrical wiring or movement.

## Motor bench test — only after securing an external regulated supply

- Confirm the **INJORA 35KG 360° servo** power voltage on its label (previously identified as 4.8–6.0 V). Use a regulated **6 V** supply with adequate current capability, current limiting and a physical power disconnect. Have lab staff verify the supply settings with a meter before connecting.
- Power the Uno separately from USB. **Never use Arduino 5 V for this high-torque servo, or apply 30 V directly to a servo.** Join **Arduino GND ↔ external supply negative**; external supply positive/negative power the servo; **INJORA signal → Arduino D11**. Verify the servo cable's actual color/pinout rather than assuming wire colors.
- Servo mechanically unloaded: **do not install the N52 magnet or a printed rotating cup** during this test.
- Open Serial Monitor at 115200 and send: `STATUS`, `ARM`, `SPIN 1510`, then `STOP`. The program automatically commands neutral after ~1.2 s without renewal; calibrate neutral pulse because a continuous servo's true stop signal can differ from 1500 µs.
- If it rotates unexpectedly, unplug external servo supply; `STOP` is not a hardware emergency stop.
- Record command pulse values that produce **stop / slow forward / slow reverse**. Avoid longer unattended spinning.

## Follow-up after first motor test

- Identify both DS3245SG signal lead pinouts and test **one at a time** on D9 and D10, after confirming their supply requirements and horns are disconnected from mechanical linkages.
- The existing starter firmware sends deliberately narrow positional pulses (`X 1400..1600`, `Y 1400..1600` µs). They are electrical commands, not calibrated X/Y millimeters or guaranteed safe mechanical ranges.
- Continuous servo pulse values do not reveal absolute magnet angle. The final experiment needs a marker or encoder to measure orientation versus time.
