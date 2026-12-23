# Force bench

Connect HX711 DT to GPIO4 and SCK to GPIO5, with common ground and
3.3 V logic. Channel A at gain 128 uses red E+, black E−, green A+,
white A− for the Diitao kit. Its 5 kg rating is about 49 N at the specified
load point. The listing specifies 5–10 V excitation. Verify response at
3.3 V before relying on it. If needed use a front end with separate
excitation and 3.3 V digital supply. Never apply 5 V to GPIO.

With power disconnected, set both Waveshare Bus Servo Adapter (A)
jumpers to A. Connect TX to TX (GPIO0), RX to RX (GPIO1) and GND to GND
as [Waveshare specifies](https://www.waveshare.com/wiki/Bus_Servo_Adapter_(A)#UART_Control).
Use USB for the KB2040 and the servo's rated DC supply for the adapter.
Use one STS3215 in position mode with a unique ID at 1 Mbps.

Run `mise run kb2040-build`. To replace the board program, hold BOOT,
tap RESET and release BOOT. Copy the printed force.uf2 to its RPI-RP2
volume. The board reboots and exposes a USB serial device.

Run from the repo on the USB host. Close the stream with Ctrl+C before
running another command. Use the ID reported by scan in place of 1.

```sh
mise run kb2040 -- scan
mise run kb2040 -- --id 1 stream
mise run kb2040 -- tare             # unloaded, mounted and stable
mise run kb2040 -- calibrate 500    # 500 g at the intended load point
mise run kb2040 -- --id 1 stream
```

Tare and calibration each take the median of 20 samples. Calibration sets
the positive force direction and stores the scale in ~/.kb2040-force.json.
Taring preserves the scale. Recalibrate after changing the cell, mounting,
electronics or leverage. Verify zero and a second known mass independently.

## Moving the servo

Support the mechanism and keep clear. Check the reported position, error
and available travel. Keep a physical power cutoff within reach.
`mise run kb2040 -- --id 1 jog -8` requests a small negative move.
Each jog permits ±1–64 ticks within 0–4095 at 100 ticks/s. A confirmed
goal register does not prove arrival. Check the stream. If a command
times out, motion may already have begun. Torque stays enabled even if
USB disconnects. Use `mise run kb2040 -- --id 1 off` to release it.
The force reading is telemetry only. There is no force cutoff.

## USB CDC

Send ASCII lines ending in LF. Commands are `watch ID`, `jog ID DELTA`
and `off ID`. For continuous motion, `drive ID SPEED` starts a jog with
signed speed in encoder ticks/s (10–100 in either direction). Keep DTR
asserted and send `renew ID SPEED` every 100 ms. Renewals can change the
speed but cannot restart an expired drive. `hold ID` requests a stop at
the measured position. The firmware attempts the same stop after 250 ms
without renewal, loss of DTR or USB, or less than two ticks of directional
progress over 1.5 seconds. The STS3215 runs its position profile at the
requested speed. The board extends the goal up to 40 ticks ahead when
less than 22 remain. It never switches to continuous rotation mode.

Replies are `OK ID POSITION MODE TORQUE ERROR` or `ERR`.
The last addressed ID (initially 1) is polled with each conversion.
Scan sends watch for IDs 0–253. Sample lines are
`S MICROSECONDS RAW ID POSITION ERROR` with boot-relative time, signed
counts, encoder ticks and the servo status byte. A dash marks unavailable
data. With no HX711 conversions the board reports every 500 ms.

`bench ID` selects extended samples. It appends signed Present_Load in
tenths of a percent and torque enable (0 or 1). Registers 60–61 use bit 10
for direction, as in [Feetech ReadLoad](https://github.com/ftservo/FTServo_Arduino/blob/main/src/SMS_STS.cpp).
`watch ID` restores the original sample format.
