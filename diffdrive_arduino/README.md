# diffdrive_arduino

This ROS 2 Jazzy hardware plugin implements the serial protocol in the Articubot
Arduino firmware:

The package is a Jazzy-native adaptation based on the protocol and wheel-command
conversion in [joshnewans/diffdrive_arduino](https://github.com/joshnewans/diffdrive_arduino).

- `e\r` returns two signed encoder counts separated by a space and terminated
  by a newline.
- `o <left_pwm> <right_pwm>\r` sets left and right PWM values and returns
  `OK\n`.

The host deliberately does not send the upstream `m`/`u` commands or an empty
startup command. Those commands are not implemented by the supplied firmware.
The firmware's motor output is open-loop PWM; the `pid_*` hardware parameters
are therefore not used.

The plugin converts wheel angular velocity to counts per control period using
the configured `enc_counts_per_rev` and `loop_rate`, then clamps the resulting
PWM command to the firmware's `[-255, 255]` range. This preserves the conversion
used by the upstream driver, but actual wheel speed remains dependent on motor,
battery, and chassis conditions and must be calibrated on the physical robot.

Serial request/response I/O is bounded by `timeout_ms`. The hardware waits up
to 2500 ms for a valid encoder reply during configuration to accommodate the
Arduino Nano bootloader reset after opening its serial port.
