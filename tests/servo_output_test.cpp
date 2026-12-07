#include "fixed_wing_servo_examples.h"
#include "fake_pwm_backend.h"
#include "servo_output.h"

#include <cassert>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

using fixed_wing::FakePwmBackend;
using fixed_wing::ServoChannelConfig;
using fixed_wing::ServoError;
using fixed_wing::ServoOutput;
using fixed_wing::ServoPositionCommand;

namespace
{

class FailingPwmBackend : public fixed_wing::PwmBackend
{
public:
    explicit FailingPwmBackend(int failedPin, int failedWritePin = -1)
        : failedPin(failedPin),
          failedWritePin(failedWritePin),
          lastError("No error")
    {
    }

    bool InitializeChannel(int pin, uint32_t)
    {
        if (pin == failedPin)
        {
            lastError = "intentional test initialization failure";
            return false;
        }
        activePins.push_back(pin);
        return true;
    }

    bool WritePulseWidthMicroseconds(int pin, float)
    {
        if (pin == failedWritePin)
        {
            lastError = "intentional test PWM write failure";
            return false;
        }
        return IsActive(pin);
    }

    bool DisableChannel(int pin)
    {
        for (std::vector<int>::iterator current = activePins.begin();
             current != activePins.end(); ++current)
        {
            if (*current == pin)
            {
                activePins.erase(current);
                return true;
            }
        }
        return false;
    }

    const char *LastErrorMessage() const
    {
        return lastError;
    }

    bool IsActive(int pin) const
    {
        for (std::size_t index = 0; index < activePins.size(); ++index)
        {
            if (activePins[index] == pin)
                return true;
        }
        return false;
    }

    std::size_t ActiveChannelCount() const
    {
        return activePins.size();
    }

private:
    int failedPin;
    int failedWritePin;
    const char *lastError;
    std::vector<int> activePins;
};

ServoChannelConfig MakeConfig(
    const std::string &name,
    int pin,
    float minimumPulseUs = 1000.0f,
    float maximumPulseUs = 2000.0f,
    float neutralPulseUs = 1500.0f,
    float minimumPosition = -1.0f,
    float maximumPosition = 1.0f,
    float centerPosition = 0.0f,
    bool reversed = false,
    float calibrationOffsetUs = 0.0f,
    uint32_t frequencyHz = 50U)
{
    return ServoChannelConfig(
        name, pin, minimumPulseUs, maximumPulseUs, neutralPulseUs,
        minimumPosition, maximumPosition, centerPosition, reversed,
        calibrationOffsetUs, frequencyHz);
}

bool NearlyEqual(float left, float right)
{
    return std::fabs(left - right) < 0.01f;
}

void TestCustomPulseRangeAndNeutralPosition()
{
    FakePwmBackend backend;
    ServoOutput output(backend);
    const ServoChannelConfig rudder = MakeConfig(
        "rudder", 2, 900.0f, 2100.0f, 1400.0f,
        -2.0f, 4.0f, 1.0f);

    assert(output.Initialize(std::vector<ServoChannelConfig>(1, rudder)));
    assert(NearlyEqual(backend.PulseWidthForPin(2), 1400.0f));
    assert(output.SetPosition("rudder", -2.0f));
    assert(NearlyEqual(backend.PulseWidthForPin(2), 900.0f));
    assert(output.SetPosition("rudder", 4.0f));
    assert(NearlyEqual(backend.PulseWidthForPin(2), 2100.0f));
    assert(output.SetPosition("rudder", 1.0f));
    assert(NearlyEqual(backend.PulseWidthForPin(2), 1400.0f));
}

void TestNormalizedCommandsAndAsymmetricTravel()
{
    FakePwmBackend backend;
    ServoOutput output(backend);
    assert(output.Initialize(std::vector<ServoChannelConfig>(
        1, MakeConfig("elevator", 3, 900.0f, 2100.0f, 1450.0f,
                      -2.0f, 4.0f, 1.0f))));

    assert(output.SetNormalizedPosition("elevator", -1.0f));
    assert(NearlyEqual(backend.PulseWidthForPin(3), 900.0f));
    assert(output.SetNormalizedPosition("elevator", 1.0f));
    assert(NearlyEqual(backend.PulseWidthForPin(3), 2100.0f));
    assert(output.SetNormalizedPosition("elevator", 0.0f));
    assert(NearlyEqual(backend.PulseWidthForPin(3), 1450.0f));
}

void TestReversalCalibrationAndSaturation()
{
    FakePwmBackend backend;
    ServoOutput output(backend);
    assert(output.Initialize(std::vector<ServoChannelConfig>(
        1, MakeConfig("aileron", 4, 1000.0f, 2000.0f, 1500.0f,
                      -1.0f, 1.0f, 0.0f, true, 25.0f))));

    assert(NearlyEqual(backend.PulseWidthForPin(4), 1525.0f));
    assert(output.SetPosition("aileron", 1.0f));
    assert(NearlyEqual(backend.PulseWidthForPin(4), 1025.0f));
    assert(output.SetPosition("aileron", -1.0f));
    assert(NearlyEqual(backend.PulseWidthForPin(4), 2000.0f));
    assert(output.SetPosition("aileron", 100.0f));
    assert(NearlyEqual(backend.PulseWidthForPin(4), 1025.0f));
}

void TestOneSidedFlapRange()
{
    FakePwmBackend backend;
    ServoOutput output(backend);
    const ServoChannelConfig flaps = MakeConfig(
        "flaps", 5, 1000.0f, 2000.0f, 1000.0f,
        0.0f, 1.0f, 0.0f);

    assert(output.Initialize(std::vector<ServoChannelConfig>(1, flaps)));
    assert(NearlyEqual(backend.PulseWidthForPin(5), 1000.0f));
    assert(output.SetNormalizedPosition("flaps", 1.0f));
    assert(NearlyEqual(backend.PulseWidthForPin(5), 2000.0f));
    assert(output.SetNormalizedPosition("flaps", -1.0f));
    assert(NearlyEqual(backend.PulseWidthForPin(5), 1000.0f));
}

void TestInvalidConfigurationsAreRejectedBeforeOutput()
{
    FakePwmBackend backend;
    ServoOutput output(backend);
    const ServoChannelConfig valid = MakeConfig("left", 6);
    const ServoChannelConfig invalidPulse = MakeConfig(
        "bad_pulse", 7, 1800.0f, 1700.0f, 1750.0f);
    assert(!output.Initialize(std::vector<ServoChannelConfig>{valid, invalidPulse}));
    assert(output.LastError() == ServoError::InvalidConfiguration);
    assert(std::string(output.LastErrorMessage()).size() > 0);
    assert(!output.IsInitialized());
    assert(!backend.HasChannel(6));

    FakePwmBackend duplicateNameBackend;
    ServoOutput duplicateNameOutput(duplicateNameBackend);
    assert(!duplicateNameOutput.Initialize(std::vector<ServoChannelConfig>{
        MakeConfig("same", 8), MakeConfig("same", 9)}));
    assert(duplicateNameOutput.LastError() == ServoError::DuplicateChannelName);

    FakePwmBackend duplicatePinBackend;
    ServoOutput duplicatePinOutput(duplicatePinBackend);
    assert(!duplicatePinOutput.Initialize(std::vector<ServoChannelConfig>{
        MakeConfig("first", 10), MakeConfig("second", 10)}));
    assert(duplicatePinOutput.LastError() == ServoError::DuplicatePin);

    FakePwmBackend invalidFrequencyBackend;
    ServoOutput invalidFrequencyOutput(invalidFrequencyBackend);
    assert(!invalidFrequencyOutput.Initialize(std::vector<ServoChannelConfig>(
        1, MakeConfig("bad_frequency", 11, 1000.0f, 2000.0f,
                      1500.0f, -1.0f, 1.0f, 0.0f, false, 0.0f, 0U))));
    assert(invalidFrequencyOutput.LastError() == ServoError::InvalidConfiguration);
}

void TestCommandsFailSafelyAndBatchValidationPrecedesWrites()
{
    FakePwmBackend backend;
    ServoOutput output(backend);
    assert(output.Initialize(std::vector<ServoChannelConfig>{
        MakeConfig("left", 12), MakeConfig("right", 13)}));

    assert(!output.SetPosition("missing", 0.5f));
    assert(output.LastError() == ServoError::ChannelNotFound);
    assert(!output.SetPosition("left", std::numeric_limits<float>::quiet_NaN()));
    assert(output.LastError() == ServoError::InvalidCommand);

    const float originalPulse = backend.PulseWidthForPin(12);
    assert(!output.SetPositions(std::vector<ServoPositionCommand>{
        ServoPositionCommand("left", 1.0f),
        ServoPositionCommand("missing", 0.0f)}));
    assert(NearlyEqual(backend.PulseWidthForPin(12), originalPulse));

    assert(!output.SetPositions(std::vector<ServoPositionCommand>{
        ServoPositionCommand("left", 0.0f),
        ServoPositionCommand("left", 1.0f)}));
    assert(output.LastError() == ServoError::InvalidCommand);
}

void TestMultipleIndependentChannelsAndBatchOutput()
{
    FakePwmBackend backend;
    ServoOutput output(backend);
    assert(output.Initialize(std::vector<ServoChannelConfig>{
        MakeConfig("left_aileron", 16, 1000.0f, 2000.0f, 1500.0f,
                   -1.0f, 1.0f, 0.0f, false, 0.0f, 50U),
        MakeConfig("rudder", 17, 1100.0f, 1900.0f, 1450.0f,
                   -1.0f, 1.0f, 0.0f, false, 20.0f, 60U)}));

    assert(output.SetPositions(std::vector<ServoPositionCommand>{
        ServoPositionCommand("left_aileron", 0.5f),
        ServoPositionCommand("rudder", -0.5f)}));
    assert(NearlyEqual(backend.PulseWidthForPin(16), 1750.0f));
    assert(NearlyEqual(backend.PulseWidthForPin(17), 1295.0f));
    assert(backend.FrequencyForPin(16) == 50U);
    assert(backend.FrequencyForPin(17) == 60U);
}

void TestRuntimeConfigurationChanges()
{
    FakePwmBackend backend;
    ServoOutput output(backend);
    assert(output.Initialize(std::vector<ServoChannelConfig>(
        1, MakeConfig("elevator", 18))));
    assert(output.SetPosition("elevator", 1.0f));

    const ServoChannelConfig updated = MakeConfig(
        "elevator", 19, 800.0f, 2200.0f, 1300.0f,
        -1.0f, 1.0f, 0.0f, false, 10.0f, 100U);
    assert(output.ConfigureChannel(updated));
    assert(!backend.HasChannel(18));
    assert(backend.HasChannel(19));
    assert(backend.FrequencyForPin(19) == 100U);
    assert(NearlyEqual(backend.PulseWidthForPin(19), 1310.0f));
    assert(output.GetConfiguration("elevator") != NULL);
    assert(output.GetConfiguration("elevator")->pin == 19);

    assert(!output.ConfigureChannel(MakeConfig("rudder", 19)));
    assert(output.LastError() == ServoError::DuplicatePin);
}

void TestFailedInitializationRollsBackAndPreservesDiagnostic()
{
    FailingPwmBackend backend(21);
    ServoOutput output(backend);
    assert(!output.Initialize(std::vector<ServoChannelConfig>{
        MakeConfig("first", 20), MakeConfig("second", 21)}));
    assert(output.LastError() == ServoError::BackendFailure);
    assert(std::string(output.LastErrorMessage()) ==
           "intentional test initialization failure");
    assert(backend.ActiveChannelCount() == 0U);
    assert(!output.IsInitialized());
}

void TestFailedRuntimeReconfigurationPreservesOldChannel()
{
    FailingPwmBackend reconfigurationBackend(-1, 24);
    ServoOutput reconfigurationOutput(reconfigurationBackend);
    assert(reconfigurationOutput.Initialize(std::vector<ServoChannelConfig>(
        1, MakeConfig("rudder", 23))));
    assert(!reconfigurationOutput.ConfigureChannel(MakeConfig("rudder", 24)));
    assert(reconfigurationOutput.LastError() == ServoError::BackendFailure);
    assert(std::string(reconfigurationOutput.LastErrorMessage()) ==
           "intentional test PWM write failure");
    assert(reconfigurationBackend.IsActive(23));
    assert(!reconfigurationBackend.IsActive(24));
    assert(reconfigurationOutput.GetConfiguration("rudder")->pin == 23);
}

void TestFixedWingExamplesRequireCallerPins()
{
    const fixed_wing::FixedWingServoPins pins(30, 31, 32, 33, 34);
    const std::vector<ServoChannelConfig> examples =
        fixed_wing::CreateFixedWingServoExamples(pins, 50U);

    assert(examples.size() == 5U);
    assert(examples[0].name == "left_aileron");
    assert(examples[0].pin == 30);
    assert(examples[1].name == "right_aileron");
    assert(examples[1].pin == 31);
    assert(examples[1].reversed);
    assert(examples[2].name == "elevator");
    assert(examples[2].pin == 32);
    assert(examples[3].name == "rudder");
    assert(examples[3].pin == 33);
    assert(examples[4].name == "flaps");
    assert(examples[4].pin == 34);
    assert(examples[4].centerPosition == 0.0f);
    assert(examples[4].neutralPulseWidthUs == 1000.0f);
}

} // namespace

int main()
{
    TestCustomPulseRangeAndNeutralPosition();
    TestNormalizedCommandsAndAsymmetricTravel();
    TestReversalCalibrationAndSaturation();
    TestOneSidedFlapRange();
    TestInvalidConfigurationsAreRejectedBeforeOutput();
    TestCommandsFailSafelyAndBatchValidationPrecedesWrites();
    TestMultipleIndependentChannelsAndBatchOutput();
    TestRuntimeConfigurationChanges();
    TestFailedInitializationRollsBackAndPreservesDiagnostic();
    TestFailedRuntimeReconfigurationPreservesOldChannel();
    TestFixedWingExamplesRequireCallerPins();
    return 0;
}
