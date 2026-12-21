# Disabled XDrive rehearsal

Run `mise run firmware-rust-check` from the repository root. The first
build needs the pinned Rust toolchain, thumbv7em-none-eabihf target
and locked crates. The build installs the target if missing. The
result is `firmware/rust/target/thumbv7em-none-eabihf/release/rehearse`,
a hard-float ELF. The adjacent `rehearse.bin` carries the DFU suffix.
The build checks the 48 KiB application boundary, vectors, capability
markers and checksum without opening USB. The release uses optimization
level 2 to fit the existing three-sector update region.

Cargo also links build scripts, procedural macros and tests for the host.
Both firmware tasks prefer the system `cc`. If it is absent, uv downloads
and caches Zig 0.15.2 on first use (about 89 MiB on Linux x86-64).
This requires no system package changes. Rust still links the ARM ELF.

## Signals and scheduling

The F405 uses the Mini's 8 MHz crystal, 168 MHz CPU and 48 MHz USB.
TIM1 runs center-aligned with ARR 4200. OC4REF triggers ADC1 and ADC2
at count 3600. The priority 0 ADC interrupt reads B, C and bus, then
the MT6701 over SPI3. PC12 remains unassigned. All three compare
preloads are internal. CCER and MOE stay clear, PB12 and the six
bridge inputs stay low. There is no driver configuration or enable path.

For repeatable arithmetic with the power stage off, a synthetic shaft
turns at 60 output rpm with 8 rotor turns per output revolution. The
controller sees centered shunts and nominal 24 V. FOC folds each electrical
angle into ±π/4 and evaluates sine and cosine with single-precision
polynomials. The general math library uses software double precision
for those functions on the F405. Hardware ADC and
encoder readings are separate diagnostics. A priority 2 software
interrupt on the reserved TIM2 vector consumes each window of 20
filtered current samples and accumulated rotor counts. It publishes
the next request atomically. An outstanding window blocks overwrites
and latches a fault. USB uses priority 6 and the Embassy thread executor.

## Reading a profile

The diagnostic CDC interface uses the paired 0483:5740 identity, the
ST serial derived from the chip UID and product `XDrive disabled rehearsal`.
Send `PROFILE` followed by LF. CRLF also works. Each response starts
with `REHEARSE`. The application cannot command motion or write flash.
Counters and maxima are independent readings since boot.

- `off=1` means gate and bridge pins read low with TIM1 outputs disabled.
  Expect `ticks` and `foc_ticks` to advance by about 20,000 per second
  and `motion_ticks` by 1,000. ADC and encoder polling can continue after
  a fault stops control. Fault 19 means the previous motion window was
  still outstanding when the next one arrived.
- `b`, `c` and `bus` are raw 12-bit ADC counts. `angle` is the most recent
  usable MT6701 count, or 4294967295 before the first frame.
  `bad_frames` includes pin, transfer, CRC and magnetic status errors.
  `last_bad_tick` gives the ADC tick of the most recent failed read.
- Divide all `_max` cycle counts by 168 for microseconds. `spi_max` and
  `foc_max` measure the encoder and current calculation separately.
  `motion_max` includes preemption. `isr_max` measures the ADC handler
  through its last probe, excluding exception entry and return.
- `compute_max` and `total_max` include trigger-to-interrupt latency.
  A missed phase increments `phase_misses` and `deadline`, suppresses
  compare writes and contributes only to measurements with known start
  times. No substitute latency is added.
- `late` counts valid-phase computations over 43 µs or work reaching
  46 µs. Computations over 43 µs skip compare writes. `deadline` also
  counts interval, incomplete conversion and overlap errors.
- `fault` is zero or the first latched control or startup error
  (one-based Fault enum in src/lib.rs). `synthetic_ma` and
  `disturbance_mrad_s2` refer only to the synthetic controller.

## Software DFU

Use the [paired USB installer](../../src/robot/xdrive.md#rust-rehearsal-over-usb).
With DTR asserted and gate and bridge outputs low, `DFU?` returns
`XDRIVE RUST1 GATE_OFF` followed by eight uppercase hex digits.
The exact next line must be `ENTER DFU` followed by a space and those digits
within two seconds. This is a freshness check, not authentication.
The USB session clears the request on an invalid or intervening line.

With interrupts masked the application rechecks the pins, stops TIM1,
the injected ADCs and SPI, disconnects USB and requests a software
reset with two complementary words in retained SRAM. Startup consumes
both words before configuring clocks. A valid software reset, low outputs
and valid system memory vectors are required to jump to the STM32 ROM.
Cold starts follow normal application startup. The ROM owns flash access.
Manual boot remains essential if the application cannot service USB.

## Native validation

An independent double-precision reference checks the FOC rotation for
every 14-bit rotor count at four electrical offsets. The test reconstructs
both axes from filtered currents with a known phase input.

The current fixture comes from SERVO7 Controller::run with the bundled
host stubs and SimpleFOC 2.4.0. Each 16-row group starts with a fresh
3 A limit, B/C zeros 2000 and 1961. Columns give equal d/q limit in mV,
rotor count, B, C, bus, request in mA, filtered d/q in mA, command d/q
in mV and A/B/C timer counts. Allow one unit of rounding per result.

The motion fixture samples Servo::motion in velocity and position modes.
It records mode, elapsed ms, request A, estimated rad/s, disturbance
rad/s² and blocked state. The test reconstructs the full 180 ms input
sequence including stalls, saturation and direction changes.

Plant tests use a one-tick voltage delay, quantized encoder and noisy
two-shunt ADC. The provisional motor uses 1 Nm/A at the output and
0.00008 kg m² rotor inertia. The centered 76 g tube adds about
0.0015925 kg m², excluding the mount and ties. These are estimates.

## Commissioning boundary

Host tests cannot establish real interrupt margins. Before considering
powered firmware, verify pin levels, clocking, encoder direction and
ADC timing on hardware and repeat profiling under sustained USB traffic.
Require no late, deadline, frame or control errors. The internal compares
cannot validate external PWM edges, dead time or current sensing under
switching. A powered implementation also needs a verified gate sequence,
calibration, hardware fault handling, watchdog, command lease
and supervised release. The existing SERVO7 tools remain independent.
