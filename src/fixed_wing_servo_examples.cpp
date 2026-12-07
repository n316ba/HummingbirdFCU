#include "fixed_wing_servo_examples.h"

namespace fixed_wing
{

FixedWingServoPins::FixedWingServoPins(
    int leftAileronPin,
    int rightAileronPin,
    int elevatorPin,
    int rudderPin,
    int flapsPin)
    : leftAileron(leftAileronPin),
      rightAileron(rightAileronPin),
      elevator(elevatorPin),
      rudder(rudderPin),
      flaps(flapsPin)
{
}

std::vector<ServoChannelConfig> CreateFixedWingServoExamples(
    const FixedWingServoPins &pins,
    uint32_t frequencyHz)
{
    const float minimumPulseUs = 1000.0f;
    const float maximumPulseUs = 2000.0f;
    const float centeredPulseUs = 1500.0f;
    const float minimumPosition = -1.0f;
    const float maximumPosition = 1.0f;
    const float centerPosition = 0.0f;
    const float noCalibrationOffsetUs = 0.0f;

    std::vector<ServoChannelConfig> configurations;
    configurations.push_back(ServoChannelConfig(
        "left_aileron", pins.leftAileron, minimumPulseUs, maximumPulseUs,
        centeredPulseUs, minimumPosition, maximumPosition, centerPosition,
        false, noCalibrationOffsetUs, frequencyHz));
    configurations.push_back(ServoChannelConfig(
        "right_aileron", pins.rightAileron, minimumPulseUs, maximumPulseUs,
        centeredPulseUs, minimumPosition, maximumPosition, centerPosition,
        true, noCalibrationOffsetUs, frequencyHz));
    configurations.push_back(ServoChannelConfig(
        "elevator", pins.elevator, minimumPulseUs, maximumPulseUs,
        centeredPulseUs, minimumPosition, maximumPosition, centerPosition,
        false, noCalibrationOffsetUs, frequencyHz));
    configurations.push_back(ServoChannelConfig(
        "rudder", pins.rudder, minimumPulseUs, maximumPulseUs,
        centeredPulseUs, minimumPosition, maximumPosition, centerPosition,
        false, noCalibrationOffsetUs, frequencyHz));
    configurations.push_back(ServoChannelConfig(
        "flaps", pins.flaps, minimumPulseUs, maximumPulseUs,
        minimumPulseUs, 0.0f, maximumPosition, 0.0f,
        false, noCalibrationOffsetUs, frequencyHz));
    return configurations;
}

} // namespace fixed_wing