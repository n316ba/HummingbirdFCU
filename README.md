# Hummingbird FCU- Fixed-Wing Flight Software
<img width="475" height="475" alt="image" src="https://github.com/user-attachments/assets/a394ed27-2805-4c8b-bc22-f0bf848780e2" />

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
- Updated PlatformIO configuration and documentation

The original project and its components remain credited to Michael Wrona, thank you!
