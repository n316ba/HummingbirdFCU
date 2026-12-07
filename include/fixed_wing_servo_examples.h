#pragma once

#include <cstdint>
#include <vector>

#include "servo_output.h"

namespace fixed_wing
{

struct FixedWingServoPins
{
    FixedWingServoPins(
        int leftAileronPin,
        int rightAileronPin,
        int elevatorPin,
        int rudderPin,
        int flapsPin);

    int leftAileron;
    int rightAileron;
    int elevator;
    int rudder;
    int flaps;
};

std::vector<ServoChannelConfig> CreateFixedWingServoExamples(
    const FixedWingServoPins &pins,
    uint32_t frequencyHz);

} // namespace fixed_wing