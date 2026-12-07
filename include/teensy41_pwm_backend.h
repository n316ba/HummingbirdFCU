#pragma once

#include <map>

#include "servo_output.h"

namespace fixed_wing
{

class Teensy41PwmBackend : public PwmBackend
{
public:
    Teensy41PwmBackend();

    bool InitializeChannel(int pin, uint32_t frequencyHz);
    bool WritePulseWidthMicroseconds(int pin, float pulseWidthUs);
    bool DisableChannel(int pin);
    const char *LastErrorMessage() const;

private:
    bool IsReservedPin(int pin) const;

    std::map<int, uint32_t> channelFrequencies;
    const char *lastErrorMessage;
};

} // namespace fixed_wing