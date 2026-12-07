#include "pitot_airspeed_model.h"

#include <algorithm>
#include <cmath>

namespace fixed_wing_sim
{

PitotSensorConfig::PitotSensorConfig(
    float fullScalePressurePa,
    float offsetPa,
    float gain)
    : fullScaleDifferentialPressurePa(fullScalePressurePa),
      pressureOffsetPa(offsetPa),
      pressureGain(gain)
{
}

PitotReading::PitotReading()
    : differentialPressurePa(0.0f),
      indicatedAirspeedMps(0.0f),
      trueAirspeedMps(0.0f),
      saturated(false)
{
}

PitotAirspeedModel::PitotAirspeedModel(const PitotSensorConfig &sensorConfig)
    : config(sensorConfig),
      validConfig(
          std::isfinite(sensorConfig.fullScaleDifferentialPressurePa) &&
          sensorConfig.fullScaleDifferentialPressurePa > 0.0f &&
          std::isfinite(sensorConfig.pressureOffsetPa) &&
          std::isfinite(sensorConfig.pressureGain) &&
          sensorConfig.pressureGain > 0.0f)
{
}

bool PitotAirspeedModel::IsValid() const
{
    return validConfig;
}

bool PitotAirspeedModel::Update(
    float trueAirspeedMps,
    float airDensityKgM3,
    PitotReading &reading) const
{
    if (!validConfig ||
        !std::isfinite(trueAirspeedMps) || trueAirspeedMps < 0.0f ||
        !std::isfinite(airDensityKgM3) || airDensityKgM3 <= 0.0f)
    {
        return false;
    }

    const float dynamicPressurePa =
        0.5f * airDensityKgM3 * trueAirspeedMps * trueAirspeedMps;
    const float rawPressurePa =
        (dynamicPressurePa * config.pressureGain) + config.pressureOffsetPa;
    if (!std::isfinite(rawPressurePa))
        return false;

    const bool saturated =
        rawPressurePa < 0.0f ||
        rawPressurePa > config.fullScaleDifferentialPressurePa;
    const float measuredPressurePa = std::max(
        0.0f,
        std::min(rawPressurePa, config.fullScaleDifferentialPressurePa));

    reading.differentialPressurePa = measuredPressurePa;
    reading.indicatedAirspeedMps = std::sqrt(
        (2.0f * measuredPressurePa) / STANDARD_AIR_DENSITY_KG_M3);
    reading.trueAirspeedMps = std::sqrt(
        (2.0f * measuredPressurePa) / airDensityKgM3);
    reading.saturated = saturated;
    return true;
}

}