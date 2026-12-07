#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace fixed_wing
{

enum class ServoError
{
    None,
    InvalidConfiguration,
    DuplicateChannelName,
    DuplicatePin,
    ChannelNotFound,
    InvalidCommand,
    BackendFailure
};

const char *ServoErrorMessage(ServoError error);

struct ServoChannelConfig
{
    ServoChannelConfig(
        const std::string &channelName,
        int outputPin,
        float minimumPulseWidthUs,
        float maximumPulseWidthUs,
        float neutralPulseWidthUs,
        float minimumPosition,
        float maximumPosition,
        float centerPosition,
        bool reverseDirection,
        float calibrationOffsetUs,
        uint32_t outputFrequencyHz);

    std::string name;
    int pin;
    float minimumPulseWidthUs;
    float maximumPulseWidthUs;
    float neutralPulseWidthUs;
    float minimumPosition;
    float maximumPosition;
    float centerPosition;
    bool reversed;
    float calibrationOffsetUs;
    uint32_t frequencyHz;
};

struct ServoPositionCommand
{
    ServoPositionCommand(const std::string &channelName, float commandPosition);

    std::string name;
    float position;
};

class PwmBackend
{
public:
    virtual ~PwmBackend() {}

    virtual bool InitializeChannel(int pin, uint32_t frequencyHz) = 0;
    virtual bool WritePulseWidthMicroseconds(int pin, float pulseWidthUs) = 0;
    virtual bool DisableChannel(int pin) = 0;
    virtual const char *LastErrorMessage() const
    {
        return "PWM backend failure";
    }
};

class ServoOutput
{
public:
    explicit ServoOutput(PwmBackend &backend);

    bool Initialize(const std::vector<ServoChannelConfig> &configurations);
    bool ConfigureChannel(const ServoChannelConfig &configuration);

    bool SetPosition(const std::string &channelName, float position);
    bool SetNormalizedPosition(const std::string &channelName, float command);
    bool SetPositions(const std::vector<ServoPositionCommand> &commands);
    bool SetNormalizedPositions(const std::vector<ServoPositionCommand> &commands);

    bool IsInitialized() const;
    ServoError LastError() const;
    const char *LastErrorMessage() const;
    const ServoChannelConfig *GetConfiguration(const std::string &channelName) const;

private:
    bool ValidateConfiguration(const ServoChannelConfig &configuration) const;
    const ServoChannelConfig *FindConfiguration(const std::string &channelName) const;
    bool PositionToPulseWidth(
        const ServoChannelConfig &configuration,
        float position,
        float &pulseWidthUs) const;
    bool NormalizedToPosition(
        const ServoChannelConfig &configuration,
        float command,
        float &position) const;
    bool SetCommands(
        const std::vector<ServoPositionCommand> &commands,
        bool normalized);
    bool SetError(ServoError error);

    PwmBackend &backend;
    std::vector<ServoChannelConfig> channels;
    bool initialized;
    ServoError lastError;
    std::string lastErrorDetail;
};

} // namespace fixed_wing