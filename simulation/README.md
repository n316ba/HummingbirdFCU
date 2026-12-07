# Fixed-Wing Simulation Sensor Prototype

This isolated Native PlatformIO project contains a pure-C++ pitot airspeed
sensor model. It converts air-relative speed and local air density into a
differential-pressure reading, then derives indicated and true airspeed.

The pressure range, gain, and zero offset are configurable. Choose the pressure
range from the exact MS4525DO ordering code before matching a physical sensor.
This model currently includes range saturation and calibration offset/gain; it
does not yet model noise, filtering, sample delay, or I2C packet behavior.

The project has no Arduino, servo, motor, or physical PWM dependencies. Its
outputs are data values only.

Build the Native PlatformIO demo from the repository root with:

```sh
pio run -d simulation -e native
```

The standalone host test has no external dependencies. From this directory:

```sh
c++ -std=c++11 -Wall -Wextra -Werror -Iinclude src/pitot_airspeed_model.cpp tests/pitot_airspeed_model_test.cpp -o /tmp/pitot_airspeed_model_test
/tmp/pitot_airspeed_model_test
```

The hardware-independent servo core is tested from the repository root using
the fake PWM backend. These tests run without a Teensy or physical PWM output:

```sh
c++ -std=c++11 -Wall -Wextra -Werror -Iinclude -Isimulation/include \
	src/servo_output.cpp src/fixed_wing_servo_examples.cpp \
	simulation/src/fake_pwm_backend.cpp tests/servo_output_test.cpp \
	-o /tmp/servo_output_test
/tmp/servo_output_test
```