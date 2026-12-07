#pragma once

#include <map>

#include "servo_output.h"

namespace fixed_wing
{

class FakePwmBackend : public PwmBackend
{
public:
    bool InitializeChannel(int pin, uint32_t frequencyHz);
    bool WritePulseWidthMicroseconds(int pin, float pulseWidthUs);
    bool DisableChannel(int pin);

    bool HasChannel(int pin) const;
    uint32_t FrequencyForPin(int pin) const;
    float PulseWidthForPin(int pin) const;

private:
    struct ChannelState
    {
        ChannelState(uint32_t outputFrequencyHz, float outputPulseWidthUs);

        uint32_t frequencyHz;
        float pulseWidthUs;
    };

    std::map<int, ChannelState> channels;
};

} // namespace fixed_wing