# Disabled XDrive rehearsal

Run `mise run firmware-rust-check` from the repository root. The first
build needs the pinned Rust toolchain, thumbv7em-none-eabihf target
and locked crates. The build installs the target if missing. The
result is `firmware/rust/target/thumbv7em-none-eabihf/release/rehearse`,
a hard-float ELF. No command in this project installs it on a controller.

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
controller sees centered shunts and nominal 24 V. Hardware ADC and
encoder readings are separate diagnostics. A priority 2 software
interrupt on the reserved TIM2 vector consumes each window of 20
filtered current samples and accumulated rotor counts. It publishes
the next request atomically. An outstanding window blocks overwrites
and latches a fault. USB uses priority 6 and the Embassy thread executor.

## Reading a profile

The diagnostic CDC interface uses temporary lab IDs C0DE/CAFE.
Send `PROFILE` followed by LF. CRLF also works. There are no motion,
flash or reset commands. Each response starts with `REHEARSE`.
Counters and maxima are independent readings since boot.

- `off=1` means gate and bridge pins read low with TIM1 outputs disabled.
  Require advancing `ticks`, about 20,000 per second.
- `b`, `c` and `bus` are raw 12-bit ADC counts. `angle` is the most recent
  usable MT6701 count, or 4294967295 before the first frame.
  `bad_frames` includes pin, transfer, CRC and magnetic status errors.
- Divide `spi_max`, `foc_max`, `compute_max`, `total_max` and `motion_max`
  by 168 for microseconds. Compute and total include ADC latency.
  Total ends at the final timing probe before counter updates and
  exception return. Motion includes time preempted by ADC.
- `late` counts computation over 43 µs or work reaching 46 µs.
  Late compares are skipped. `deadline` counts carrier phase, interval,
  incomplete conversion and overlap errors. The disabled profiler
  continues counting timing violations to expose their frequency.
- `fault` is zero or the first latched control or startup error
  (one-based Fault enum in src/lib.rs). `synthetic_ma` and
  `disturbance_mrad_s2` refer only to the synthetic controller.

## Native validation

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
calibration, hardware fault handling, watchdog, command lease, recovery
and supervised release. The existing SERVO7 tools remain independent.
