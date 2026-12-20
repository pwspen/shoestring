# SERVO4 protection audit

XDrive Mini V1.0 · GIM8108-8 · MT6701 · SimpleFOC 2.4.0 · 20 December 2026

This review covers the SERVO4 package installed on the paired 24 V bench and the motor page at revision `524f39f`. It documents what the software does. It does not certify safe operating limits. No motor commands or changes to the controller were part of the review.

## Findings in priority order

1. **Stop has its own acceptance test.** Raising both tracking tolerances to 250 mA still leaves the stop caps at 160 and 180 mA and the separate combined threshold at 150 mA. A trip here calls for inspecting residual current and measurement quality, even when no tracking timer fired.
2. **The first stop cycle can inherit 199 bad drive cycles.** One timer counts either axis. The final code names the axis outside tolerance on the last cycle. It cannot tell you which axis accounted for most of the 10 ms.
3. **7 A is both a permitted request and a trip boundary.** At the maximum setting, the filtered q trip has no headroom. A request of exactly 7 A can pass validation and reaching it can trip. Even below that setting, current peaks between samples are unobserved.
4. **The configured ramp is only one of several limits.** The velocity controller's q output can change by at most 4 A/s. A 1 A change needs about 250 ms or more from that controller, regardless of velocity P. The stop path can request the same change in about 2.5 ms. Voltage headroom and motor speed matter throughout.
5. **A displayed label is not a diagnosis.** All 71 labels in the dashboard stops list occur in the firmware source and image. Several share an explanation or rarely have a distinct path to execution. The dashboard sees about one sample per 400 control cycles. No counter history or per-cycle fault recorder is transmitted.
6. **A reported fault and a verified electrical shutdown are separate facts.** The firmware attempts to disable the bridge on every latched fault. A pin verification failure replaces the original reason with `PIN`. The web state alone cannot independently verify switch or shaft state. Use the physical cutoff and inspect before resetting after a trip.

## Stop and tracking

Source references below are relative to the SERVO4 package's `src/` directory unless stated otherwise. The 20 kHz period is 50 µs. Each 1 kHz motion update covers 20 of those periods.

| Step | Rule and effect | Source |
| --- | --- | --- |
| Initiation | Releasing Hold, a server Stop or a nonzero duration expiring during drive starts controlled stopping. The timer starts when firmware acts on the request. A Stop during offset acquisition or rehearsal disables immediately. Subsequent Stops do not restart the 30 ms window. | cycle.h 68–105 |
| Demand | The outer motion command stops updating. Each current cycle moves the **requested q** toward exactly zero by up to 20 mA, nominally 400 A/s. d target remains zero. The inner PI controllers keep operating with their existing integral state, voltage limits and feedback. There is no commanded standstill or measured speed condition for completing Stop. | servo.h 86–128 |
| Tracking caps | During drive, q and d tolerances are independently selectable at 1–250 mA. At Stop, each becomes the smaller of its setting and 160 mA q or 180 mA d. Tighter settings stay tight. The old tracking count survives. | cycle.h 98–105, main.cpp 63 |
| `TRACK_Q`, `TRACK_D`, `TRACK_DQ` | Count one bad cycle if absolute requested minus measured q exceeds q tolerance **or** absolute measured d exceeds d tolerance. Equality passes. Both must pass simultaneously to clear the count. At 200 consecutive bad cycles, latch the code for q, d or both on that last cycle. Runs during drive and stopping, after current calculation and before the quiet test. | cycle.h 136–141 |
| Quiet interval | After each reduction, the internal floating-point q request must equal zero and the sum of absolute filtered d and q readings must be **strictly below 150 mA**. Require 40 consecutive qualifying cycles. One failed cycle clears the entire streak. The sum is sensitive to how the current is split between axes. A 120 mA vector entirely on one axis passes, the same magnitude split equally gives about 170 mA and fails. | cycle.h 142–147 |
| `DECAY` | At cycle 600 of stopping (30 ms), latch if the quiet streak has not reached 40. Success on cycle 600 wins. The deadline includes the q request ramp. A tracking, timing or other earlier trip takes precedence. Both a successful stop and this fault call the shutdown routine. Only success returns to idle. | cycle.h 123–147, main.cpp 34–50 |
| Units | q request is truncated toward zero in mA for tracking and reporting. Measured axes are rounded to the nearest mA after filtering. Seeing 0 mA requested on screen alone does not establish internal exact zero. | controller.h 95–96, 119–135, main.cpp 71–76 |

### Stop timing examples

These are host calculations using the firmware's single-precision slew function from the stated starting request. The zero-reaching cycle can be the first quiet cycle. No simulated time below guarantees the motor will settle in that time.

| Initial q magnitude | Cycles until zero | Time until zero | Earliest success | Time left after zero |
| --- | ---: | ---: | ---: | ---: |
| 0.25 A | 13 | 0.65 ms | 2.60 ms | 29.35 ms |
| 1 A | 51 | 2.55 ms | 4.50 ms | 27.45 ms |
| 3 A | 151 | 7.55 ms | 9.50 ms | 22.45 ms |
| 5 A | 251 | 12.55 ms | 14.50 ms | 17.45 ms |
| 7 A | 351 | 17.55 ms | 19.50 ms | 12.45 ms |

Rounding can add one cycle. With a valid starting request and uninterrupted execution, the ramp alone fits inside the deadline. **A DECAY label by itself does not mean the rotor was turning, that the motor was overloaded, or that the final current was high.** A late streak of 39 good readings is enough to trip. A moving motor can generate back EMF, and a low voltage cap or weak integral compensation can leave residual current. Noise, offset drift and timing of the stop can produce similar symptoms. None is established for the reported incident.

## Current, voltage and PWM

The selected q limit below is C in amperes. The controller measures B and C phase shunts at 80× gain and reconstructs A as −B−C. The nominal scale is 20.15 mA per ADC count. The raw and filtered checks operate at 20 kHz. The d/q low-pass time constant is 100 µs, approximately one-third new sample and two-thirds prior output each cycle.

| Check | Boundary and effect | Source |
| --- | --- | --- |
| `SETPOINT`, `Q_REQUEST` | Absolute outer-loop setpoint or inner request **above** C faults. Equality is allowed. SimpleFOC also constrains the setpoint to ±C. | servo.h 111–120, controller.h 108 |
| `PHASE_A`, `PHASE_B`, `PHASE_C` | Each unfiltered absolute phase current must stay **below** min(C + 0.45 A, 7 A). A is reconstructed. | controller.h 62–66, 101–107 |
| `RAW_VECTOR` | A²+B²+C² ≥ 73.5 A² faults. This corresponds to 7 A amplitude-invariant Clarke magnitude. It can trip with every phase below 7 A. | controller.h 109–110 |
| `CURRENT_D`, `CURRENT_Q` | Either filtered axis magnitude ≥ min(C + 0.25 A, 7 A) faults. The margin starts shrinking above C = 6.75 A. | controller.h 62–66, 123–124 |
| `FILTERED_VECTOR` | Filtered d²+q² ≥ 49 A² faults. No angular dependence like the separate Stop sum. | controller.h 125 |
| `BUS_LOW`, `BUS_HIGH` | Any bus ADC sample below 1,372 or above 1,698 faults, including idle. Accepted range is nominally 21.007–25.999 V at 3.3 V reference and 19:1 scaling. The server separately requires 23–25 V to start a powered run. | bench.h 13–17, cycle.h 4–6 |
| PI clipping | Scale the selected d and q limits together by min(1, R / hypot(dLimit,qLimit)). R = measured bus × 779 / 4200 × 2 / √3. At 24 V, R ≈ 5.14 V, so equal large settings give about 3.63 V each. Scaling uses both configured limits even when d demand is zero. Each PI clamps its integrator and output. | controller.h 52–60, 113–119, SimpleFOC common/pid.cpp |
| `VOLTAGE_D`, `VOLTAGE_Q` | Post-PI magnitude above its effective cap faults. Reaching the cap normally only sets warning 64. Clipping can contribute to tracking or stop failure. | controller.h 126–128 |
| `PWM_MISSING` | SimpleFOC failed to deliver phase commands to the in-memory driver that cycle. | controller.h 111–122 |
| `SWING_A`, `SWING_B`, `SWING_C` | Internal phase command deviation from the 12 V midpoint must be strictly below measured bus × 780 / 4200, about 4.46 V at 24 V. This preserves the sampling window. | controller.h 129–133 |
| `PWM_A`, `PWM_B`, `PWM_C` | After conversion and rounding, each compare value must be in 1,320–2,880 inclusive, about 31.43–68.57% duty. | controller.h 134–140, loop.h 5–12 |

At **C = 250 mA**, phase trips start at 700 mA, filtered axes at 500 mA and vectors at 7 A. At **C = 1 A**, these are 1.45 A, 1.25 A and 7 A. The tracking and quiet requirements do not automatically scale with C. Neither phase nor q current is DC supply current.

## Motion and feedback

| Check | Boundary and effect | Source |
| --- | --- | --- |
| `RAW_SPEED` | Absolute net change ≥142 rotor counts per motion update, approximately 65.00 output rpm at 1 kHz. This can catch a speed burst missed by displayed speed. | servo.h 90–93 |
| `FILTERED_SPEED` | Absolute filtered rotor speed above 63 output rpm equivalent. Filter applies 1/8 of the new difference each ms. The dashboard speed instead uses a 10 ms rotor difference. | servo.h 105–106, cycle.h 23–26 |
| `TORQUE_SPEED` | Filtered absolute speed above the selected torque-mode speed limit faults, also during stopping. In position mode the selected speed caps the controller's command. Velocity mode uses the target as a setpoint. Neither enforces the target as an instantaneous speed trip. | servo.h 104–119 |
| `POSITION_TRAVEL` | Only position mode. Trip when absolute relative rotor displacement exceeds floor((travel in millidegrees × 131072 − 1) / 360000), checked every control cycle including stopping. The target must be strictly inside that travel. No such travel limit in torque or velocity. Displayed displacement wraps after an estimated output turn. | servo.h 53–57, 84–95 |
| `ANGLE_RANGE` | Defensive check for a raw reading ≥16,384. Normal 14-bit extraction already bounds it. | controller.h 104, frame.h 26–33 |
| `FEEDBACK_LOST` | During drive and stopping, one unusable sample holds the prior angle. A second consecutive unusable sample trips, even for different causes. An SPI transport error can trip on the first sample. In idle, bad data resets readiness. | servo.h 24–41, cycle.h 17–20, 34–37 |
| Encoder assumptions | 14-bit angle, 21 pole pairs, inverted raw direction, electrical offset 4.14355119 rad and 8:1 gearing. No independent output encoder or live validation of alignment, phase order, ratio, backlash or encoder attachment. A frozen valid angle can escape validity checks. | controller.h 93–97, servo.h 4–19 |

### Warning bits

Warnings accumulate until the next accepted check or start. A warning alone does not latch the controller. Some warnings also cause data rejection or start cancellation.

| Mask | Condition | Additional effect |
| ---: | --- | --- |
| 1 | All ones or CRC-6 mismatch across the 18-bit payload. A zero word with valid CRC is accepted. | Reject sample. |
| 2 | Strong, weak, reserved magnetic status or lost tracking. Push bit alone is allowed. | Reject sample. |
| 4 | During drive or stopping, wrapped angle step above 12 counts per tick or above 24 following one rejected reading. | Reject sample. Bits 1, 2 and 4 feed the same consecutive-loss guard. |
| 8 | Not ready on start or check, or movement above 16 counts from the anchor in rehearsal or calibration. | Refuse unready request, warn during rehearsal, cancel calibration to idle. |
| 16 | More than 91 counts of accumulated reverse travel during nonzero velocity drive. Forward travel reduces the accumulator down to zero. | Warning and accumulator reset. |
| 32 | Fewer than four net forward counts in a 500 ms window of nonzero velocity drive. | Warning even if a very slow command or ramp explains it. No separate stall shutdown. |
| 64 | Either current PI magnitude reaches its effective voltage limit during drive or stopping. | Sticky indication including transient saturation. Synthetic rehearsal clears it. |

Sources include frame.h 25–33, servo.h 16–41 and 90–130, and cycle.h 34–43, 77–82 and 113–130. The encoder status strings `CHECK_SSI`, `STRONG`, `WEAK`, `RESERVED` and `TRACK_LOST` belong to decoding. SERVO4 reports these conditions via warning bits rather than distinct stop codes.

## Boot, readiness and calibration

The state sequence is idle → rehearsal → idle → offsets → drive → stopping → idle. The bridge enable is expected low in idle, rehearsal and halt. **Offsets already enables the driver**, with the six phase inputs held low. Rehearsal exercises timer pins with the driver disabled.

| Check | Boundary and effect | Source |
| --- | --- | --- |
| Clock setup, `CLOCK` | HAL oscillator or PLL setup failure enters the platform error handler before normal telemetry. The app requires an advancing cycle counter, 168 MHz core, 42 MHz APB1, 84 MHz APB2 and APB2 divider 2. | clock.cpp, main.cpp 105–115 |
| `PINS` | EN_GATE low, other SPI devices deselected, open-drain clock reads high after 20 µs and low after 5 µs driven low, encoder deselected at idle. These tests do not verify every wire under load. | spi3.h 17–58 |
| `START` | Require phase outputs off, TIM1 top 4200 and trigger 3600, ADC injected trigger configuration, ADC1 scan and interrupt flags, ADC1 ranks B then bus (channels 10 and 6), ADC2 C (11). | sampling.h 47–92 |
| Ready | Require 20,000 stable ticks (1 s). A rejected frame clears stability. A shift above 16 rotor counts restarts the window at the new angle. An early request is refused with warning 8, never queued for later motion. | cycle.h 34–50 |
| `UNCHECKED`, `NO_HIGH` | Starting without a passed rehearsal latches. Rehearsal lasts 10,000 cycles (500 ms) and must observe the common high PWM state at least once with gate enable low. It uses synthetic 60 output rpm, neutral shunts, 7 A and 5.56 V settings with default gains. It does **not** test the selected gains, live current response, or every switching edge. A pass survives normal stops with no time expiry. A new check, fault or reset clears it. | cycle.h 44–67, 113–134, main.cpp 44–49 |
| `DRIVER` | nFAULT low when enabled trips, except through the initial wake interval. Polling begins after 240 ticks (12 ms) of offset setup. No continuous SPI fault-register breakdown. | cycle.h 10–15 |
| `GAIN`, `GAIN_UNVERIFIED` | Replace 13 encoder transactions on ticks 240–252 with driver transactions. Check selection, transfer, reset values 0x1400/0x1800, zero status 1, matching status 2 with device ID, control 1 readback 0x1010 and two 0x180C gain reads. A bad transaction or reply latches GAIN. Incomplete verification after 400 settling ticks latches GAIN_UNVERIFIED. | gain.h, spi3.h 91–120, cycle.h 13–17 and 75–85 |
| `OFFSET_RANGE` | After settling for 20 ms, each of 2,048 readings on each shunt must be 1,792–2,304 counts inclusive. Total scheduled offset time is 122.4 ms. | bench.h 19–21, cycle.h 75–95 |
| `NOISE_B`, `NOISE_C`, `OFFSET_B`, `OFFSET_C` | Reject peak-to-peak spread above 36 counts, B mean outside 1,967–2,031 or C mean outside 1,929–1,993. This checks startup only. There is no continuous offset correction. | cycle.h 83–95 |
| Cancel without a fault | Movement above 16 counts from the original anchor during offsets cancels the run with warning 8. A missing final encoder sample also cancels. A Stop during setup or rehearsal disables the bridge immediately. | cycle.h 68–96 |

## USB commands and fixed controller limits

The firmware validates all fields on every run, even fields unused by the chosen mode. Values below are in user units after wire scaling. The defaults describe the initial form or firmware settings, not necessarily the run that tripped.

| Setting | Accepted values | Other limits |
| --- | --- | --- |
| Mode and target | Torque, velocity or relative position. Signed torque target within the q setting, velocity within the speed setting, position strictly inside travel. | No change of mode or gains during an active command. Torque mode ramps the requested current by at most 4 mA/ms. |
| q current and speed | 50–7,000 mA and 0.1–60 output rpm. Initial q limit 200 mA. | The q setting is a demand ceiling. Percent controls use 7 A as 100%, independent of the PSU. Separate instantaneous and filtered trips apply. Velocity mode permits a zero target. |
| d and q voltage | Each 0.1–5.56 V, initially 0.48 V. | Shared bus-dependent scaling applies every cycle. Saturation warning has no minimum duration. |
| Tracking | 1–250 mA per axis. Initially 160 q and 180 d. | Fixed 10 ms timer, Stop caps and 30 ms quiet deadline described above. |
| Current PI | P 0.1–0.8, I 0–1,500. Initially 0.55 and 1,150. | Same on d and q. D zero, 50 µs step, no PI output slew limit. Integrator and total output limited independently on each axis. |
| Velocity PID | P 0.01–10, I 0–2, D 0–0.0002. Initially 0.16, 0.5 and 0. | 1 ms update in rotor rad/s. Output constrained to the q setting with **4 A/s** slew in velocity and position. |
| Velocity target ramp | 0.1–60 output rpm/s, initially 5.968. | Velocity mode only. It neither replaces the q slew limit nor limits actual acceleration. |
| Position | P 1–15, initially 8. Relative travel 0.1–360°, initially 10°. | Target approaches goal at the selected speed. Position feedback has a 2 ms low-pass filter. P output is speed-limited with an additional 5 rotor rad/s² slew (about 5.97 output rpm/s). |
| Duration | Zero for held operation, otherwise 100 ms–1 hour, counted from drive. | Web Hold uses zero. Every powered session still needs fresh renewals, including during offsets. Held drive wraps its elapsed counter each second without restarting control. |

Sources include commands.h 5–25, servo.h 53–81 and 104–120, controller.h 68–95, SimpleFOC common/pid.cpp and common/base_classes/FOCMotor.cpp, and the motor form and server validators.

| Check | Condition and effect | Source |
| --- | --- | --- |
| `COMMAND` | Malformed or out-of-range packet while active. Printable ASCII only, ≤111 characters before LF, no CR. Exact command, field count, separators, unsigned 32-bit timestamps, 17 integer run fields and validated ranges. Invalid lines ignored in idle. | commands.h 27–89, main.cpp 127–146 |
| `BUSY` | Another Start or Check outside idle. Halt ignores ordinary commands. Stop during stopping does not extend the deadline. | cycle.h 28–75 |
| `USB` | Losing USB DTR during any active phase including rehearsal and stopping, or DTR absent at acceptance. The parser resets when DTR drops. | cycle.h 10 and 46, main.cpp 127–132 |
| `START_STALE`, `KEEP_STALE` | Accepted start, test or renewal timestamp must be within 2,400 device ticks (120 ms) of now using unsigned subtraction. | commands.h, cycle.h 44–48, servo.h 135–148 |
| `KEEP_RUN`, `KEEP_ORDER` | Session must match. Renewal timestamp must advance strictly using wrap-aware comparison. | servo.h 135–148 |
| `TIMEOUT` | During offsets or drive the last accepted timestamp must be less than 4,000 ticks old (200 ms). Age is measured from the stamped tick, not USB receipt. Expiry wins over a simultaneous drive Stop or renewal. No lease check during stopping or rehearsal. | cycle.h 68–75, servo.h 135–148 |

## Timing, SPI and output integrity

The ADC interrupt is the control loop. The first failed guard generally wins. Checks before current calculation can retain a previous d/q measurement. The shutdown pin check can override any reason.

| Check | Condition and effect | Source |
| --- | --- | --- |
| `ADC_PHASE` | Down-counting TIM1, counter ≤4,200 and elapsed time from trigger ≤12 µs. The down-slope starts about 3.57 µs after trigger. | bench.h 24–38, main.cpp 80–100 |
| `ADC_INCOMPLETE`, `ADC_OVERRUN` | Both injected conversion completion flags must be set, neither ADC may report overrun. | main.cpp 80–100 |
| `ADC_PERIOD` | Except first tick, interrupt starts must be 47–53 µs apart. | main.cpp 80–100 |
| `APERTURE` | During rehearsal, drive and stopping, read all three high-side MCU inputs low and low-side inputs high at sampling. This is a logic-level check, not a measurement of actual MOSFET conduction. | main.cpp 89–94 |
| `SPI_IDLE`, `GATE_STATE` | Before processing, gate pin must match the bus expectation, all selects high, clock low. Separately compare enable expectation against controller phase. A physical enable mismatch usually trips SPI_IDLE first. | cycle.h 7–9, spi3.h 17–28 |
| `BUS_CONFLICT` | Wrong select, gate or idle levels around the 24-bit encoder read. MT6701 selected alone during transfer, idle checked after release. | protocol.h 29–53, spi3.h 17–28 |
| `SPI_TIMEOUT`, `SPI_ERROR`, `CLOCK_ERROR` | SPI3 at 5.25 MHz. Status waits share a 24 µs deadline from selection. Final hold and release add time. Fault on overrun, mode fault, frame format or peripheral CRC error. CLOCK_ERROR is a decoder label with no producer in this SPI3 implementation. The boot CLOCK check is separate. | protocol.h 7–53, spi3.h 32–91 |
| `PHASE_PINS` | Outside PWM operation require all six phase input pins low, channel enables zero and main output disabled. | cycle.h 9, sampling.h 8–15 |
| `TIMER_OUTPUTS`, `TIMER_DEADTIME` | During PWM require CCER = 0x555 and BDTR = main output enable plus 84 ticks (0.5 µs) dead time. No TIM1 hardware break input enabled here. | cycle.h 106–114, main.cpp 50–64 |
| `TIMER_PERIOD`, `TIMER_MODE` | Require top 4,200, repetition counter 1, CCMR1 = 0x6868 and low byte of CCMR2 = 0x68. These are specific register checks, not full continuous timer readback. | cycle.h 106–114 |
| `LATE` | Elapsed time above 43 µs before writing the next three compare preloads. | cycle.h 120–127 |
| `DEADLINE`, `ADC_OVERLAP` | Trip at ≥46 µs recorded peak including entry latency, or either ADC already reporting the next completion. Peak resets on accepted Start or Check. Publishing and final interrupt bookkeeping follow the timing check. The full 50 µs shown on screen is not usable work time. | main.cpp 80–104, cycle.h 47–51 |
| `PIN` | Disable bridge, clear enables, return phase pins to GPIO, clear compares and deselect. Fault if outputs or gate do not read off. Supersedes the original reason, including during an otherwise clean stop. | main.cpp 34–49, sampling.h 8–15 |

## Hardware, resets and gaps in coverage

- **Independent watchdog.** After carrier startup, the STM32 watchdog uses the independent low-speed oscillator, prescaler 4 and reload 31. At 32 kHz this is nominally 4 ms, subject to oscillator variation. The ADC interrupt feeds it during normal operation and in halt when the gate pin is low. It detects a stalled interrupt, not bad control math or a stuck browser. A reset loses the run and trip record and does not resume drive. There is no named watchdog trip in the USB protocol. See main.cpp 96–126.
- **Software update.** Entry to DFU is allowed only in idle or halt with outputs confirmed off, enable not expected and the enable pin low. Handoff disables the bridge, stops SPI, disconnects USB and feeds the watchdog during the delay. The reset path checks a software reset and two complementary ticket words, holds enable low and checks enable, RAM stack bounds and alignment, Thumb state and entry address within the first 29 KiB of system ROM. A failed jump check falls through to normal boot. See main.cpp 127–146 and update.cpp.
- **DRV8301.** Control word 0x1010 selects latched MOSFET overcurrent protection, selector zero. Table 13 lists 60 mV nominal drain-to-source threshold. The electrical characteristics separately list a 0.125–2.4 V range at PVDD ≥8 V. Do not infer a guaranteed 60 mV trip from register readback or use it as a calibrated amp limit. MOSFET on-resistance, temperature and detection time matter. Control word 0x180C selects 80× current sense gain. TI lists PVDD undervoltage at 5.9 V falling and 6 V rising, DVDD undervoltage protection, GVDD undervoltage around 8 V and overvoltage around 16 V. Driver junction warning and shutdown are nominally 130 °C and 150 °C respectively. These are IC characteristics, not programmable motor limits. The firmware polls the shared fault output, without decoding the cause continuously or supervising the separate warning output. Gate supply protection does not absorb DC bus regeneration. See [TI DRV8301 SLOS719F](https://www.ti.com/lit/ds/symlink/drv8301.pdf), electrical characteristics, sections 7.3, 7.6 and 8.1.1.
- **Manual prerequisites.** TI calls for each SH_X phase node below 8.5 V relative to DC negative when enabling. SERVO4 does not measure those three voltages. Neither readiness nor a passed rehearsal verifies this, the fuse, supply current limiting, physical cutoff, secured bare unloaded motor, thermal condition or the required unused J4 pin 5 (shared driver MOSI).
- **Unmeasured hazards.** No winding temperature or thermal model, sustained-current time budget, independent shaft or load sensor, external-force limit, direct PSU current measurement, regenerative energy limit, or independent confirmation of physical gate voltage. The displayed bridge current uses a duty-weighted average of sampled shunt currents and omits losses and electronics. Its power estimate is not overcurrent protection. See controller.h 26–42. A power supply current limit alone does not bound recirculating phase current.

## Server and browser checks

These can refuse a start or initiate Stop independently of firmware. **A DECAY report does not identify who requested Stop.** For example, the server can request it while the operator is still holding the button.

| Layer | Conditions and response |
| --- | --- |
| Web requests | Same-origin check with non-null origin, JSON and 1–1,024 byte body. One server session, paired USB identity and node verification, exclusive serial access, session token and increasing sequence. Superseded holds ignored. A connection cannot take over an active run. |
| USB reader | 80 ms read and 30 ms write timeouts. Validate version, field count, flags, tick and run ranges, 14-bit rotor, warning mask, 1–250 mA tolerances and estimated bridge current within ±7 A. Nonfault reports need OK, valid bus and work in 1–7,727 cycles. Require initial gate-off marker and idle or fault state, then same version. Reject oversize partial lines above 200 bytes, malformed reports and nonfault tick gaps outside 1–4,000. Reader checks 1.2 s first sample, 250 ms subsequent silence and 2 s session inactivity. |
| Start and rehearsal | Server needs idle, ready, no active run, latest report received less than 90 ms ago and a known browser tick ≤80 ms behind. It sends the latest tick. Powered Start also requires a passed check, 23–25 V bus estimate and all settings valid. The browser limits position targets to 0.01° steps inside travel. In velocity mode it sends 60 rpm as speed ceiling. |
| Hold | Browser echoes device time about every 40 ms after run acknowledgment. No automatic renewals from polling or streaming. Server requests Stop at 160 ms without an advancing hold, on a hold with telemetry receipt age ≥90 ms, unknown or over-80-ms-old echo, or estimated age ≥100 ms. Repeated or wrong-run holds can be ignored. Firmware still independently enforces 120 ms freshness and 200 ms expiry. |
| Release and disconnect | Pointer/key release, loss of focus, page hiding or disconnect can end a hold. Browser has a 350 ms acknowledgment watchdog, 500 ms command fetch timeout, 3 s initial and 1 s subsequent stream watchdog. Server attempts Stop on close if a run is pending or the latest state is drive, offsets or test. Closing the port can also drop DTR and trip USB before controlled stopping finishes. Transport timeouts are detection targets, not guaranteed physical shutdown times. |

Sources at the dashboard revision are page.py 239–288, motor.py 14–130, 156–280 and 283–389, and motor.js 240–267, 330–375 and 410 onward. A network failure, browser message or missing telemetry alone cannot establish the state of the power stage.

## Visibility at the audited revision

The [current dashboard and recorder](motor.md#optional-20-khz-capture) address several gaps below. This section describes the original SERVO4 image and page at the revision above.

1. **The DECAY sample is recoverable.** Both tracking and decay decisions follow the current calculation. SERVO4 retains the last q request, d/q readings, d/q voltage commands, effective tracking thresholds, warning mask, bus and latest speed estimate. The page restricts Trip details and the final history point to tracking faults (motor.js 107–133 and 415–424). It can expose these same fields for DECAY without a flash. For other earlier faults the current result can be stale.
2. **The path to the trip is missing.** Normal telemetry at 50 Hz samples once per 20 ms. A 10 ms tracking failure can happen between reports. The last 2 ms of stopping can be entirely invisible. Halt reports repeat frozen data roughly every 100 ms while the tick can continue to advance. Bridge estimate is reported as zero outside drive and stopping. Speed updates every 10 ms. A warning can predate the fault. The idle encoder line reports the last good word and prints fixed OK and zero error fields. Use warning bits and readiness for validity.
3. **The page cannot independently verify shutdown.** The serial gate-off marker requires the firmware's off checks at transmission. The server verifies a marker on initial connection, then uses the phase field. A fault state alone is not a fresh off marker. A failed off check can prevent a new session from getting that marker.
4. **Some limits are largely invisible.** The page lists DECAY and the tracking faults and mentions the stop caps under Run limits. It lacks a combined view of the stop phase, effective caps, shared timer carried from drive, q slew, remaining time and quiet count. The displayed 50 µs period hides the 43 µs preload and 46 µs work deadlines. A saturation warning does not distinguish one clipped sample from sustained clipping.

## Recommendations

| Priority | Decision |
| --- | --- |
| First, improve visibility | Expose DECAY's retained measurement, combined absolute sum, actual stop tolerances, latest bus and speed, voltage commands, warning history and a separately verified gate-off indicator. Show run and stopping limits side by side, including clamps and fixed ramps. Label stale readings. |
| Next, record the cause | At 20 kHz retain stop origin, drive-to-stop transition tick, time until requested zero, final and longest quiet streak, last reset reason, per-axis and combined tracking counts, peak and final raw and filtered currents, offset statistics and duration of voltage clipping. Freeze a short pre-trip buffer in RAM. Report after shutdown. Cross-check host Stop reasons by session. |
| Review likely nuisance trips with data | DECAY is the first candidate to evaluate for noise sensitivity. Compare its sum and uninterrupted streak against a magnitude and measured noise envelope offline. Separate persistent residual current from isolated spikes. For tracking, distinguish load steps, voltage saturation and poor regulation from a missing response. Review per-axis timing and the handoff at Stop. Reconcile 7 A request headroom with actual motor, shunt and bridge capability. |
| Keep independent guards | Preserve shutdown on unsafe measured current, timing faults, lost feedback, driver faults and loss of control. Do not extend energized stopping time or raise thresholds on this incident alone. A more permissive threshold could mask a real current fault. Keep the existing cutoff and inspection procedure. |

External load changes how much torque the motion loop requests. Tracking error measures how well the inner loop delivers that current. It does not directly measure external force. The selected q cap, phase trips, tracking timer and Stop quiet test answer different questions.

## Audit evidence

- Checked the SERVO4 package manifest and compared the packaged binary with the PlatformIO servo build. Application SHA-256 was `bcc2e1e89daac59c799b3ac34d39122920262768d7c62b94a0c718c60fc4ca84`. The prior installation reported full-flash readback `e26802196f3b89bab9a1793e149750c75fe1cacde2f6cc4ba5f2ad002f8cd11d`. No new device readback was performed. Earlier diagnostic images and other servo versions have different checks.
- Compared the 71 fault labels in motor.html with the application source and strings in servo.bin. All matched. This counts labels, not independent hardware mechanisms or proven reachable paths. Checked seven warning bits separately.
- Ran the package's host checks and an additional C++ fixture using the production cycle and control logic with synthetic ADC and encoder inputs. Simulated pins and plant inputs cannot validate motor dynamics, analog accuracy, actual switch timing or the cause of the reported trip.

| Offline stop case | Observed result |
| --- | --- |
| Clean sensors and zero request | Normal shutdown after 40 qualifying cycles. |
| Fixed test angle, B sample shifted by four counts | Filtered d 56 mA and q 74 mA. Sum 130 mA. Normal stop. |
| Same fixture, five counts | d 70 mA and q 93 mA. Sum 163 mA. Zero tracking count. DECAY at cycle 600. |
| Seven counts with 250 mA tolerances | Effective stop settings 160 and 180 mA. DECAY with no tracking violation. |
| Residual through cycle 559 versus 560, then baseline input | 40 qualifying cycles at deadline passed. 39 qualifying cycles faulted. |
| Four perturbed samples every 40 cycles | DECAY with tracking count zero. |
| 199 bad drive samples and one bad stop sample | TRACK_DQ on the first stop cycle. |
| Expired drive lease and Stop together | TIMEOUT before controlled stopping. |
