#pragma once

namespace fixed_wing_sim
{

constexpr float STANDARD_AIR_DENSITY_KG_M3 = 1.225f;

struct PitotSensorConfig
{
    PitotSensorConfig(
        float fullScaleDifferentialPressurePa,
        float pressureOffsetPa = 0.0f,
        float pressureGain = 1.0f);

    float fullScaleDifferentialPressurePa;
    float pressureOffsetPa;
    float pressureGain;
};

struct PitotReading
{
    PitotReading();

    float differentialPressurePa;
    float indicatedAirspeedMps;
    float trueAirspeedMps;
    bool saturated;
};

class PitotAirspeedModel
{
public:
    explicit PitotAirspeedModel(const PitotSensorConfig &config);

    bool IsValid() const;
    bool Update(
        float trueAirspeedMps,
        float airDensityKgM3,
        PitotReading &reading) const;

private:
    PitotSensorConfig config;
    bool validConfig;
};

}