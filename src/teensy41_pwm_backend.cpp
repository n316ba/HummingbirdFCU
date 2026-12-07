#include "teensy41_pwm_backend.h"

#include <Arduino.h>
#include <cmath>

#include "hummingbird_config.h"

namespace fixed_wing
{

namespace
{

const float kMicrosecondsPerSecond = 1000000.0f;
const uint32_t kAnalogWriteResolutionBits = 16U;
const uint32_t kAnalogWriteMaximum = (1U << kAnalogWriteResolutionBits) - 1U;
const int kWire2SdaPin = 25;
const int kWire2SclPin = 24;
const uint32_t kMinimumAnalogWriteFrequencyHz = 1U;
const uint32_t kMaximumAnalogWriteFrequencyHz = 1000000U;

int PwmTimerResource(int pin)
{
    switch (pin)
    {
    case 0:
    case 42:
    case 43:
        return 0x011;
    case 1:
    case 44:
    case 45:
        return 0x010;
    case 2:
    case 3:
        return 0x042;
    case 4:
    case 33:
        return 0x020;
    case 5:
        return 0x021;
    case 6:
    case 9:
        return 0x022;
    case 7:
    case 8:
    case 25:
        return 0x013;
    case 10:
        return 0x110;
    case 11:
        return 0x112;
    case 12:
        return 0x111;
    case 13:
        return 0x120;
    case 14:
        return 0x132;
    case 15:
        return 0x133;
    case 18:
        return 0x131;
    case 19:
        return 0x130;
    case 22:
        return 0x040;
    case 23:
        return 0x041;
    case 24:
    case 46:
    case 47:
        return 0x012;
    case 28:
    case 29:
        return 0x031;
    case 36:
    case 37:
        return 0x023;
    case 51:
        return 0x033;
    case 54:
        return 0x030;
    default:
        return -1;
    }
}

} // namespace

Teensy41PwmBackend::Teensy41PwmBackend()
    : lastErrorMessage("No error")
{
}

bool Teensy41PwmBackend::InitializeChannel(int pin, uint32_t frequencyHz)
{
    if (pin < 0 || PwmTimerResource(pin) < 0)
    {
        lastErrorMessage = "Pin is not a PWM-capable Teensy 4.1 digital pin";
        return false;
    }
    if (IsReservedPin(pin))
    {
        lastErrorMessage = "Pin is reserved by existing Hummingbird FCU hardware";
        return false;
    }
    if (frequencyHz < kMinimumAnalogWriteFrequencyHz ||
        frequencyHz > kMaximumAnalogWriteFrequencyHz)
    {
        lastErrorMessage = "PWM frequency is outside the supported 1 Hz to 1 MHz range";
        return false;
    }

    const int timerResource = PwmTimerResource(pin);
    for (std::map<int, uint32_t>::const_iterator channel =
             channelFrequencies.begin();
         channel != channelFrequencies.end(); ++channel)
    {
        if (channel->first != pin &&
            PwmTimerResource(channel->first) == timerResource &&
            channel->second != frequencyHz)
        {
            lastErrorMessage =
                "PWM frequency conflicts with another active channel on the same timer";
            return false;
        }
    }

    analogWriteResolution(kAnalogWriteResolutionBits);
    analogWriteFrequency(pin, frequencyHz);
    pinMode(pin, OUTPUT);
    channelFrequencies[pin] = frequencyHz;
    lastErrorMessage = "No error";
    return true;
}

bool Teensy41PwmBackend::WritePulseWidthMicroseconds(
    int pin,
    float pulseWidthUs)
{
    const std::map<int, uint32_t>::const_iterator frequency =
        channelFrequencies.find(pin);
    if (frequency == channelFrequencies.end() ||
        !std::isfinite(pulseWidthUs) || pulseWidthUs <= 0.0f)
    {
        lastErrorMessage = "PWM output pin is not initialized or pulse width is invalid";
        return false;
    }

    const float periodUs = kMicrosecondsPerSecond / frequency->second;
    if (pulseWidthUs >= periodUs)
    {
        lastErrorMessage = "Pulse width must be shorter than the PWM period";
        return false;
    }

    const float dutyCycle = pulseWidthUs / periodUs;
    const uint32_t dutyValue = static_cast<uint32_t>(
        std::lround(dutyCycle * static_cast<float>(kAnalogWriteMaximum)));
    analogWrite(pin, static_cast<int>(dutyValue));
    lastErrorMessage = "No error";
    return true;
}

bool Teensy41PwmBackend::DisableChannel(int pin)
{
    const std::map<int, uint32_t>::iterator frequency =
        channelFrequencies.find(pin);
    if (frequency == channelFrequencies.end())
    {
        lastErrorMessage = "PWM output pin is not initialized";
        return false;
    }

    analogWrite(pin, 0);
    digitalWrite(pin, LOW);
    channelFrequencies.erase(frequency);
    lastErrorMessage = "No error";
    return true;
}

const char *Teensy41PwmBackend::LastErrorMessage() const
{
    return lastErrorMessage;
}

bool Teensy41PwmBackend::IsReservedPin(int pin) const
{
    return pin == RED_LED || pin == GRN_LED || pin == VCC_PIN ||
           pin == kWire2SdaPin || pin == kWire2SclPin;
}

} // namespace fixed_wing