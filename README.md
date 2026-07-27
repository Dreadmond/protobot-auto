# protobot-auto

Autonomous wander firmware for a Microbots ProtoBot (CodeCell C6 Drive, ESP32-C6).

## Why it does not use the ProtoBot library for control
`ProtoBot::Run()` is not a passive service call: it executes the vendor library's
own behaviours, including MicroLink BLE app control and modes persisted in EEPROM.
A sketch that calls `Run()` but never `Drive()` can still drive the robot - this
happened, on USB power, contradicting the library's apparent STATE_BAT_RUN gate.
So the ProtoBot library is not in `lib_deps` at all (it also defines a global
`CodeCell myCodeCell`, which collides at link time). Control is CodeCell +
DriveCell only: if this file is not commanding a motor, no motor turns.

## Sensor orientation (measured, not documented by the vendor)
- Onboard VCNL4040 faces the robot's TOP in normal stance. The robot is designed
  to run either way up; **inverted, that sensor faces the floor** and reads
  ~19,850 cts on a surface vs ~600 over open air. So this firmware drives ONLY
  when inverted, where it has a genuine cliff sensor.
- Eye-Light FlexPCB VCNL4030 @ 0x51 is the FORWARD sensor and is fitted as
  standard, despite the vendor library printing "EyeLight Sensor not found" - its
  own init fails while direct I2C works. Driven directly here. Clear view ~610.
- Forward in the inverted stance is `Drive(true, true)`, derived from the vendor
  `DriveHandler` (upright forward is `false`; the orientation handler swaps it).

## Safety model
Drives only on battery AND only inverted. Startup floor calibration, cliff trip
at a fraction of that baseline, forward-obstacle trip, tilt trip. Escapes by
reversing first (ground just traversed is the only known-safe patch) then turning
to a yaw target. Flip upright, pick it up, or plug in USB to stop.

## Live tuning over MQTT - no reflash needed
Publish to `protobot/cmd`:

    stop | go | recal | status
    set kp=1.2 | set kd=0.2 | set cruise=70 | set turn=65 | set rev=60
    set cliff=0.45 | set front=250 | set tilt=25

Telemetry on `protobot/telemetry` (2 Hz JSON), hazards on `protobot/event`,
LWT on `protobot/status`.
