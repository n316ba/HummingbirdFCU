#include "servo_output.h"

#include <algorithm>
#include <cmath>

namespace fixed_wing
{

namespace
{

struct PendingOutput
{
    int pin;
    float pulseWidthUs;
};

} // namespace

const char *ServoErrorMessage(ServoError error)
{
    switch (error)
    {
    case ServoError::None:
        return "No error";
    case ServoError::InvalidConfiguration:
        return "Invalid servo configuration";
    case ServoError::DuplicateChannelName:
        return "Duplicate servo channel name";
    case ServoError::DuplicatePin:
        return "PWM pin is assigned to more than one servo channel";
    case ServoError::ChannelNotFound:
        return "Servo channel was not found";
    case ServoError::InvalidCommand:
        return "Servo command is not finite or is otherwise invalid";
    case ServoError::BackendFailure:
        return "PWM backend failed to initialize, write, or disable a channel";
    }
    return "Unknown servo error";
}

ServoChannelConfig::ServoChannelConfig(
    const std::string &channelName,
    int outputPin,
    float minimumPulse,
    float maximumPulse,
    float neutralPulse,
    float minimumCommand,
    float maximumCommand,
    float centerCommand,
    bool reverse,
    float offset,
    uint32_t outputFrequency)
    : name(channelName),
      pin(outputPin),
      minimumPulseWidthUs(minimumPulse),
      maximumPulseWidthUs(maximumPulse),
      neutralPulseWidthUs(neutralPulse),
      minimumPosition(minimumCommand),
      maximumPosition(maximumCommand),
      centerPosition(centerCommand),
      reversed(reverse),
      calibrationOffsetUs(offset),
      frequencyHz(outputFrequency)
{
}

ServoPositionCommand::ServoPositionCommand(
    const std::string &channelName,
    float commandPosition)
    : name(channelName), position(commandPosition)
{
}

ServoOutput::ServoOutput(PwmBackend &pwmBackend)
        : backend(pwmBackend),
            initialized(false),
            lastError(ServoError::None),
            lastErrorDetail()
{
}

bool ServoOutput::Initialize(
    const std::vector<ServoChannelConfig> &configurations)
{
    if (initialized || configurations.empty())
        return SetError(ServoError::InvalidConfiguration);

    for (std::size_t index = 0; index < configurations.size(); ++index)
    {
        if (!ValidateConfiguration(configurations[index]))
            return SetError(ServoError::InvalidConfiguration);

        for (std::size_t other = 0; other < index; ++other)
        {
            if (configurations[index].name == configurations[other].name)
                return SetError(ServoError::DuplicateChannelName);
            if (configurations[index].pin == configurations[other].pin)
                return SetError(ServoError::DuplicatePin);
        }
    }

    for (std::size_t index = 0; index < configurations.size(); ++index)
    {
        const ServoChannelConfig &configuration = configurations[index];
        if (!backend.InitializeChannel(configuration.pin, configuration.frequencyHz))
        {
            SetError(ServoError::BackendFailure);
            for (std::size_t active = 0; active < index; ++active)
                backend.DisableChannel(configurations[active].pin);
            return false;
        }

        float neutralPulseWidthUs = 0.0f;
        if (!PositionToPulseWidth(
                configuration,
                configuration.centerPosition,
                neutralPulseWidthUs))
        {
            SetError(ServoError::InvalidConfiguration);
            backend.DisableChannel(configuration.pin);
            for (std::size_t active = 0; active < index; ++active)
                backend.DisableChannel(configurations[active].pin);
            return false;
        }
        if (!backend.WritePulseWidthMicroseconds(
                configuration.pin,
                neutralPulseWidthUs))
        {
            SetError(ServoError::BackendFailure);
            backend.DisableChannel(configuration.pin);
            for (std::size_t active = 0; active < index; ++active)
                backend.DisableChannel(configurations[active].pin);
            return false;
        }
    }

    channels = configurations;
    initialized = true;
    return SetError(ServoError::None);
}

bool ServoOutput::ConfigureChannel(const ServoChannelConfig &configuration)
{
    if (!initialized)
        return SetError(ServoError::InvalidConfiguration);
    if (!ValidateConfiguration(configuration))
        return SetError(ServoError::InvalidConfiguration);

    std::size_t channelIndex = channels.size();
    for (std::size_t index = 0; index < channels.size(); ++index)
    {
        if (channels[index].name == configuration.name)
            channelIndex = index;
    }

    for (std::size_t index = 0; index < channels.size(); ++index)
    {
        if (index != channelIndex && channels[index].pin == configuration.pin)
            return SetError(ServoError::DuplicatePin);
    }

    if (channelIndex == channels.size())
    {
        if (!backend.InitializeChannel(configuration.pin, configuration.frequencyHz))
            return SetError(ServoError::BackendFailure);

        channels.push_back(configuration);
        float neutralPulseWidthUs = 0.0f;
        if (!PositionToPulseWidth(
                configuration,
                configuration.centerPosition,
                neutralPulseWidthUs) ||
            !backend.WritePulseWidthMicroseconds(
                configuration.pin,
                neutralPulseWidthUs))
        {
            channels.pop_back();
            SetError(ServoError::BackendFailure);
            backend.DisableChannel(configuration.pin);
            return false;
        }

        return SetError(ServoError::None);
    }

    const ServoChannelConfig previous = channels[channelIndex];
    const bool hardwareChanged =
        previous.pin != configuration.pin ||
        previous.frequencyHz != configuration.frequencyHz;

    if (hardwareChanged &&
        !backend.InitializeChannel(configuration.pin, configuration.frequencyHz))
    {
        return SetError(ServoError::BackendFailure);
    }

    float neutralPulseWidthUs = 0.0f;
    if (!PositionToPulseWidth(
            configuration,
            configuration.centerPosition,
            neutralPulseWidthUs) ||
        !backend.WritePulseWidthMicroseconds(
            configuration.pin,
            neutralPulseWidthUs))
    {
        SetError(ServoError::BackendFailure);
        if (hardwareChanged)
            backend.DisableChannel(configuration.pin);
        return false;
    }

    channels[channelIndex] = configuration;
    if (hardwareChanged && previous.pin != configuration.pin &&
        !backend.DisableChannel(previous.pin))
    {
        return SetError(ServoError::BackendFailure);
    }

    return SetError(ServoError::None);
}

bool ServoOutput::SetPosition(
    const std::string &channelName,
    float position)
{
    return SetCommands(
        std::vector<ServoPositionCommand>(1, ServoPositionCommand(channelName, position)),
        false);
}

bool ServoOutput::SetNormalizedPosition(
    const std::string &channelName,
    float command)
{
    return SetCommands(
        std::vector<ServoPositionCommand>(1, ServoPositionCommand(channelName, command)),
        true);
}

bool ServoOutput::SetPositions(
    const std::vector<ServoPositionCommand> &commands)
{
    return SetCommands(commands, false);
}

bool ServoOutput::SetNormalizedPositions(
    const std::vector<ServoPositionCommand> &commands)
{
    return SetCommands(commands, true);
}

bool ServoOutput::IsInitialized() const
{
    return initialized;
}

ServoError ServoOutput::LastError() const
{
    return lastError;
}

const char *ServoOutput::LastErrorMessage() const
{
    if (lastError == ServoError::BackendFailure)
    {
        if (!lastErrorDetail.empty())
            return lastErrorDetail.c_str();
        return backend.LastErrorMessage();
    }
    return ServoErrorMessage(lastError);
}

const ServoChannelConfig *ServoOutput::GetConfiguration(
    const std::string &channelName) const
{
    return FindConfiguration(channelName);
}

bool ServoOutput::ValidateConfiguration(
    const ServoChannelConfig &configuration) const
{
    return !configuration.name.empty() && configuration.pin >= 0 &&
           std::isfinite(configuration.minimumPulseWidthUs) &&
           std::isfinite(configuration.maximumPulseWidthUs) &&
           std::isfinite(configuration.neutralPulseWidthUs) &&
           configuration.minimumPulseWidthUs > 0.0f &&
           configuration.minimumPulseWidthUs <= configuration.neutralPulseWidthUs &&
           configuration.neutralPulseWidthUs <= configuration.maximumPulseWidthUs &&
           configuration.minimumPulseWidthUs < configuration.maximumPulseWidthUs &&
           std::isfinite(configuration.minimumPosition) &&
           std::isfinite(configuration.maximumPosition) &&
           std::isfinite(configuration.centerPosition) &&
           configuration.minimumPosition <= configuration.centerPosition &&
           configuration.centerPosition <= configuration.maximumPosition &&
           configuration.minimumPosition < configuration.maximumPosition &&
           std::isfinite(configuration.calibrationOffsetUs) &&
           configuration.frequencyHz > 0;
}

const ServoChannelConfig *ServoOutput::FindConfiguration(
    const std::string &channelName) const
{
    for (std::size_t index = 0; index < channels.size(); ++index)
    {
        if (channels[index].name == channelName)
            return &channels[index];
    }
    return NULL;
}

bool ServoOutput::PositionToPulseWidth(
    const ServoChannelConfig &configuration,
    float position,
    float &pulseWidthUs) const
{
    if (!std::isfinite(position))
        return false;

    const float limitedPosition = std::max(
        configuration.minimumPosition,
        std::min(position, configuration.maximumPosition));
    float normalized = 0.0f;
    if (limitedPosition < configuration.centerPosition)
    {
        normalized = (limitedPosition - configuration.centerPosition) /
                     (configuration.centerPosition - configuration.minimumPosition);
    }
    else if (limitedPosition > configuration.centerPosition)
    {
        normalized = (limitedPosition - configuration.centerPosition) /
                     (configuration.maximumPosition - configuration.centerPosition);
    }

    if (configuration.reversed)
        normalized = -normalized;

    if (normalized < 0.0f)
    {
        pulseWidthUs = configuration.neutralPulseWidthUs +
                       normalized *
                           (configuration.neutralPulseWidthUs -
                            configuration.minimumPulseWidthUs);
    }
    else
    {
        pulseWidthUs = configuration.neutralPulseWidthUs +
                       normalized *
                           (configuration.maximumPulseWidthUs -
                            configuration.neutralPulseWidthUs);
    }

    pulseWidthUs += configuration.calibrationOffsetUs;
    if (!std::isfinite(pulseWidthUs))
        return false;

    pulseWidthUs = std::max(
        configuration.minimumPulseWidthUs,
        std::min(pulseWidthUs, configuration.maximumPulseWidthUs));
    return true;
}

bool ServoOutput::NormalizedToPosition(
    const ServoChannelConfig &configuration,
    float command,
    float &position) const
{
    if (!std::isfinite(command))
        return false;

    const float limitedCommand = std::max(-1.0f, std::min(command, 1.0f));
    if (limitedCommand < 0.0f)
    {
        position = configuration.centerPosition +
                   limitedCommand *
                       (configuration.centerPosition - configuration.minimumPosition);
    }
    else
    {
        position = configuration.centerPosition +
                   limitedCommand *
                       (configuration.maximumPosition - configuration.centerPosition);
    }
    return true;
}

bool ServoOutput::SetCommands(
    const std::vector<ServoPositionCommand> &commands,
    bool normalized)
{
    if (!initialized)
        return SetError(ServoError::InvalidConfiguration);
    if (commands.empty())
        return SetError(ServoError::InvalidCommand);

    std::vector<PendingOutput> pendingOutputs;
    pendingOutputs.reserve(commands.size());

    for (std::size_t index = 0; index < commands.size(); ++index)
    {
        const ServoChannelConfig *configuration = FindConfiguration(commands[index].name);
        if (configuration == NULL)
            return SetError(ServoError::ChannelNotFound);

        for (std::size_t previous = 0; previous < index; ++previous)
        {
            if (commands[index].name == commands[previous].name)
                return SetError(ServoError::InvalidCommand);
        }

        float position = commands[index].position;
        if (normalized &&
            !NormalizedToPosition(*configuration, commands[index].position, position))
        {
            return SetError(ServoError::InvalidCommand);
        }

        float pulseWidthUs = 0.0f;
        if (!PositionToPulseWidth(*configuration, position, pulseWidthUs))
            return SetError(ServoError::InvalidCommand);

        PendingOutput output = {configuration->pin, pulseWidthUs};
        pendingOutputs.push_back(output);
    }

    for (std::size_t index = 0; index < pendingOutputs.size(); ++index)
    {
        if (!backend.WritePulseWidthMicroseconds(
                pendingOutputs[index].pin,
                pendingOutputs[index].pulseWidthUs))
        {
            return SetError(ServoError::BackendFailure);
        }
    }

    return SetError(ServoError::None);
}

bool ServoOutput::SetError(ServoError error)
{
    lastError = error;
    lastErrorDetail = error == ServoError::BackendFailure
                          ? backend.LastErrorMessage()
                          : "";
    return error == ServoError::None;
}

} // namespace fixed_wing