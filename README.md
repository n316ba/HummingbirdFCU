# Hummingbird fixed wing software
<img width="200" height="200" alt="logo" src="https://github.com/user-attachments/assets/a394ed27-2805-4c8b-bc22-f0bf848780e2" />

[![Build](https://github.com/michaelwro/HummingbirdFCU/actions/workflows/build.yml/badge.svg?branch=main)](https://github.com/michaelwro/HummingbirdFCU/actions/workflows/build.yml)

This project is a modified version of the original Hummingbird FCU flight software, developed by Michael Wrona.

Originally designed for quadcopters, I've modified and extended parts of the software to explore its use in fixed-wing aircraft (whaatt???). My additions include a pitot airspeed model for calculating indicated and true airspeed, along with calibration, testing, and native build support.

**original author:** Michael Wrona, *B.S. Aerospace Engineering*  
**original repo:** [HummingbirdFCU](https://github.com/michaelwro/HummingbirdFCU)

**original author's links:**
- Blog: [mwrona.com](https://mwrona.com/)
- YouTube: [@MicWro Engr](https://www.youtube.com/channel/UCIeZzuXHGm7zqSFvT8xGoIQ)

## changes

- added a pitot airspeed model (`pitot_airspeed_model.h/.cpp`)
- added indicated and true airspeed calculations
- added sensor calibration and saturation handling
- added a native C++ demonstration and tests
- added hardware-independent servo output configuration and PWM backends
- updated PlatformIO configuration and documentation
- more to come...

The original project and its components remain credited to Michael Wrona, thank you!

## servo output

The servo system is designed to work independently of Arduino and Teensy-specific code. Each `ServoChannelConfig` lets you set up a servo's name, pin, pulse limits, neutral position, command range, direction, calibration offset, and PWM frequency.

There are two ways to control a servo:
- `SetPosition()` sets the servo to a specific configured position.
- `SetNormalizedPosition()` uses a value between -1 and +1.

Both methods automatically apply the servo's direction and calibration offset, then keep the output within the configured pulse limits.

The fixed-wing examples are just starting points. They use 1000-2000 us pulse limits and a 50hz frequency. The right aileron is reversed, and the flaps use a one-sided 0-1 range. No default pins are included, so you must provide pins that have been checked for your specific aircraft and board setup.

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

You can also change a servo's settings while the program is running using `ConfigureChannel()`. It takes a complete `ServoChannelConfig` and resets that channel to its neutral position.

The servo system is currently separate from the automatic flight-control system. If something goes wrong, you can check `LastError()` or `LastErrorMessage()` for details.

## servo tests and builds

You can run the servo tests directly on your computer without connecting a Teensy or any servos. These tests use a fake PWM backend to simulate the outputs.

Run the following commands from the repository root:

```sh
c++ -std=c++11 -Wall -Wextra -Werror -Iinclude -Isimulation/include \
  src/servo_output.cpp src/fixed_wing_servo_examples.cpp \
  simulation/src/fake_pwm_backend.cpp tests/servo_output_test.cpp \
  -o /tmp/servo_output_test
/tmp/servo_output_test
```

To build the native pitot demonstration with the fake backend:

```sh
pio run -d simulation -e native
```

To build the Teensy 4.1 firmware:

```sh
pio run -e teensy41
```

## Teensy 4.1 hardware requirements

The Teensy backend uses `analogWriteResolution(16)`, `analogWriteFrequency()`, and `analogWrite()` to generate PWM signals.

It supports requested frequencies from 1hz to 1mhz, as long as the selected pulse width fits within the PWM period. The pin must also support PWM.

There are a few hardware limitations to keep in mind:
- pins that share a hardware timer submodule must use the same PWM frequency.
- the backend will reject conflicting frequency settings.
- pins 14 and 15 are already used for status LEDs.
- pin 22 is used for voltage sensing.
- pins 24 and 25 are used by the Teensy 4.1 `Wire2` bus.

Make sure to check the Teensy 4.1 pinout and timer documentation before choosing pins and frequencies. Also check for conflicts with any external hardware or other software running on the board.

**Important:** Servos need their own appropriate external power supply. Connect the supply's ground to the flight controller's ground. The PWM signal only controls the servo; it does not power it.

Finally, the fake PWM backend only simulates output values. It does not generate actual electrical signals. The servo outputs are also not currently enabled in the firmware's main loop.

Thanks for reading I guess! <3
