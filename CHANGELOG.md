# Changelog

All notable changes to this project are documented here.

## Versioning

```
vMAJOR.MINOR
```

| Part | Bumped when |
|---|---|
| **MAJOR** | a big change: different controller family (MPC, NN), new hardware, protocol break, or a change that makes old plotter/firmware incompatible |
| **MINOR** | small but user-visible additions or fixes on the same architecture (new signal, new mode, tuning change, bug fix) |

Every release gets:

1. an entry here,
2. an updated `docs/VERSION_x.md` (+ `.pdf`),
3. a git tag: `git tag v1.0 && git push --tags`.

---

## [v1.0] — 2026-12-04

First working release.

### Added
- PWM motor drive on RB14, direction on RD1/RD8 (L298N), 20 kHz.
- Quadrature encoder on RC8/RC9, X4 decoding, filtered speed measurement.
- Closed-loop speed control: PI + dead-zone feedforward (0.55) + reference ramp (+5 rpm/s).
- Manual / closed-loop mode select (flag bit 1 of the command frame).
- Command link PC → dsPIC: 6-byte frame, 20 Hz, sync + XOR checksum, hold on invalid.
- Telemetry dsPIC → PC: 9 × int16 at 100 Hz (rpm reference, speed, duty, voltage, current,
  ramped reference, raw count, error).
- Bus voltage and motor current through an INA228 read by an ESP32-C3 and forwarded on UART2.
- Python plotter/command panel: 4 tiles, 2 channels each, Run/Stop/Manual, duty slider,
  rpm reference box, typed commands, CSV/PNG recording.
- Documentation: wiring diagram, release notes, plotter manual.

### Verified
- 10 rpm and 20 rpm steps track the reference; reverse works.
- Bus voltage 12.0 V, current 0.10 A at 100 % no load.
- Encoder calibration 12 083.8 counts per output revolution (theoretical 12 100).

### Known issues
- No command timeout, no over-current / over-voltage protection.
- Startup overshoot on large steps (dead zone); mitigated by the ramp.
- Manual ↔ PI switching is not bumpless.
- dsPIC I2C path unused (R2018a blockset limitation); sensor runs on the ESP32.
