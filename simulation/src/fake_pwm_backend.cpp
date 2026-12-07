#include "fake_pwm_backend.h"

#include <cmath>
#include <utility>

namespace fixed_wing
{

FakePwmBackend::ChannelState::ChannelState(
    uint32_t outputFrequencyHz,
    float outputPulseWidthUs)
    : frequencyHz(outputFrequencyHz), pulseWidthUs(outputPulseWidthUs)
{
}

bool FakePwmBackend::InitializeChannel(int pin, uint32_t frequencyHz)
{
    if (pin < 0 || frequencyHz == 0)
        return false;

    channels.erase(pin);
    channels.insert(std::make_pair(pin, ChannelState(frequencyHz, 0.0f)));
    return true;
}

bool FakePwmBackend::WritePulseWidthMicroseconds(int pin, float pulseWidthUs)
{
    std::map<int, ChannelState>::iterator channel = channels.find(pin);
    if (channel == channels.end() ||
        !std::isfinite(pulseWidthUs) || pulseWidthUs <= 0.0f)
    {
        return false;
    }

    channel->second.pulseWidthUs = pulseWidthUs;
    return true;
}

bool FakePwmBackend::DisableChannel(int pin)
{
    return channels.erase(pin) == 1;
}

bool FakePwmBackend::HasChannel(int pin) const
{
    return channels.find(pin) != channels.end();
}

uint32_t FakePwmBackend::FrequencyForPin(int pin) const
{
    const std::map<int, ChannelState>::const_iterator channel = channels.find(pin);
    return channel == channels.end() ? 0U : channel->second.frequencyHz;
}

float FakePwmBackend::PulseWidthForPin(int pin) const
{
    const std::map<int, ChannelState>::const_iterator channel = channels.find(pin);
    return channel == channels.end() ? 0.0f : channel->second.pulseWidthUs;
}

} // namespace fixed_wing