#include "pitot_airspeed_model.h"

#include <cassert>
#include <cmath>

using fixed_wing_sim::PitotAirspeedModel;
using fixed_wing_sim::PitotReading;
using fixed_wing_sim::PitotSensorConfig;

int main()
{
    PitotAirspeedModel seaLevelPitot(PitotSensorConfig(1500.0f));
    PitotReading reading;

    assert(seaLevelPitot.Update(20.0f, 1.225f, reading));
    assert(std::fabs(reading.differentialPressurePa - 245.0f) < 0.01f);
    assert(std::fabs(reading.indicatedAirspeedMps - 20.0f) < 0.01f);
    assert(std::fabs(reading.trueAirspeedMps - 20.0f) < 0.01f);
    assert(!reading.saturated);

    PitotAirspeedModel altitudePitot(PitotSensorConfig(1500.0f));
    assert(altitudePitot.Update(20.0f, 0.9f, reading));
    assert(std::fabs(reading.trueAirspeedMps - 20.0f) < 0.01f);
    assert(reading.indicatedAirspeedMps < reading.trueAirspeedMps);

    PitotAirspeedModel biasedPitot(PitotSensorConfig(1000.0f, 10.0f, 2.0f));
    assert(biasedPitot.Update(10.0f, 1.225f, reading));
    assert(std::fabs(reading.differentialPressurePa - 132.5f) < 0.01f);

    PitotAirspeedModel limitedPitot(PitotSensorConfig(500.0f));
    assert(limitedPitot.Update(40.0f, 1.225f, reading));
    assert(reading.differentialPressurePa == 500.0f);
    assert(reading.saturated);

    PitotAirspeedModel invalidPitot(PitotSensorConfig(0.0f));
    assert(!invalidPitot.IsValid());
    assert(!invalidPitot.Update(10.0f, 1.225f, reading));

    PitotAirspeedModel validPitot(PitotSensorConfig(1000.0f));
    assert(!validPitot.Update(10.0f, 0.0f, reading));
    assert(!validPitot.Update(-1.0f, 1.225f, reading));

    return 0;
}