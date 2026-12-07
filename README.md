# Hummingbird fixed wing software
<img width="200" height="200" alt="logo" src="https://github.com/user-attachments/assets/a394ed27-2805-4c8b-bc22-f0bf848780e2" />

[![Build](https://github.com/michaelwro/HummingbirdFCU/actions/workflows/build.yml/badge.svg?branch=main)](https://github.com/michaelwro/HummingbirdFCU/actions/workflows/build.yml)

This project is a modified version of the original Hummingbird FCU flight software, developed by Michael Wrona.

Originally designed for quadcopters, I've modified and extended parts of the software to explore its use in fixed-wing aircraft. My additions include a pitot airspeed model for calculating indicated and true airspeed, along with calibration, testing, and native build support.

**original author:** Michael Wrona, *B.S. Aerospace Engineering*  
**original repo:** [HummingbirdFCU](https://github.com/michaelwro/HummingbirdFCU)

**original author's links:**
- Blog: [mwrona.com](https://mwrona.com/)
- YouTube: [@MicWro Engr](https://www.youtube.com/channel/UCIeZzuXHGm7zqSFvT8xGoIQ)

## changes

- Added a pitot airspeed model (`pitot_airspeed_model.h/.cpp`)
- Added indicated and true airspeed calculations
- Added sensor calibration and saturation handling
- Added a native C++ demonstration and tests
- Added hardware-independent servo output configuration and PWM backends
- Updated PlatformIO configuration and documentation

The original project and its components remain credited to Michael Wrona, thank you!

## servo output

The servo core is independent of Arduino and Teensy APIs. Each
`ServoChannelConfig` specifies a name, pin, minimum/maximum/neutral pulse widths,
minimum/maximum/center command positions, direction, calibration offset, and
PWM frequency. `SetPosition()` accepts a configured position; normalized
commands use `SetNormalizedPosition()` with a range of -1 to +1. Both paths
apply direction and calibration, then clamp to the configured pulse limits.

The fixed-wing examples are illustrative only. They use 1000-2000 us pulse
limits and a 50 Hz frequency; the right aileron is reversed, and flaps use a
one-sided 0-1 command range. They deliberately have no pin defaults. Supply
pins verified for the exact aircraft and board arrangement:

```cpp
fixed_wing::FixedWingServoPins pins(
	leftAileronPin, rightAileronPin, elevatorPin, rudderPin, flapsPin);
std::vector<fixed_wing::ServoChannelConfig> channels =
	fixed_wing::CreateFixedWingServoExamples(pins, 50U);

fixed_wing::Teensy41PwmBackend pwm;
fixed_wing::ServoOutput servos(pwm);
if (!servos.Initialize(channels))
	Serial.println(servos.LastErrorMessage());

servos.SetNormalizedPosition("left_aileron", 0.25f);
```

Change an individual channel at runtime with `ConfigureChannel()`; it accepts
the same complete configuration structure and re-centers the channel. The
system is not connected to the firmware's automatic flight-control logic.
Errors are available as `LastError()` and `LastErrorMessage()`.

## servo tests and builds

Run the host-only servo tests from the repository root; no Arduino board or
physical PWM output is used:

```sh
c++ -std=c++11 -Wall -Wextra -Werror -Iinclude -Isimulation/include \
  src/servo_output.cpp src/fixed_wing_servo_examples.cpp \
  simulation/src/fake_pwm_backend.cpp tests/servo_output_test.cpp \
  -o /tmp/servo_output_test
/tmp/servo_output_test
```

Build the native pitot demonstration and fake backend with
`pio run -d simulation -e native`. Build the Teensy 4.1 firmware with
`pio run -e teensy41`.

## Teensy 4.1 hardware requirements

The Teensy backend uses `analogWriteResolution(16)`,
`analogWriteFrequency(pin, frequencyHz)`, and `analogWrite()` duty values to
produce pulse-width PWM. It accepts requested frequencies from 1 Hz to 1 MHz
and rejects pulse widths that do not fit within the selected period. Actual
output requires a PWM-capable Teensy pin; non-PWM pins are rejected. Channels
sharing a hardware timer submodule must use the same frequency, and conflicting
requests are rejected. Verify each pin/frequency combination against the
Teensy 4.1 pinout and timer documentation.

The backend rejects pins already assigned in this firmware: 14 and 15 for the
status LEDs, 22 for voltage sensing, and 24/25 for the Teensy 4.1 `Wire2` bus.
The examples cannot determine conflicts with external shields, wiring, or other
software; check those before initializing channels. Power servos from an
appropriate external supply and connect its ground to the FCU ground. The PWM
signal does not provide servo power. Native fake-backend pulse values are
simulated data, not electrical PWM, and the servo outputs are not enabled by
the firmware main loop.
