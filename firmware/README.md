# Arduino Uno firmware

Open [robot_controller.ino](robot_controller/robot_controller.ino)
with [mpu_guard.h](robot_controller/mpu_guard.h) in the same directory.
The sketch and directory must share the same base name.

For the Arduino AVR core, this command compiles without uploading.

```bash
arduino-cli compile --fqbn arduino:avr:uno firmware/robot_controller
```

See the [physical connections](../docs/hardware/README.md) and
[recovery experiments](../docs/experiments/06-reliability/wiring.md).
The firmware implements both IMU streaming and motor control. A normal
repository build does not flash a device.
