#include "pitot_airspeed_model.h"

#include <iostream>

int main()
{
    const fixed_wing_sim::PitotSensorConfig sensorConfig(1500.0f);
    const fixed_wing_sim::PitotAirspeedModel pitot(sensorConfig);
    fixed_wing_sim::PitotReading reading;

    if (!pitot.Update(20.0f, 1.225f, reading))
        return 1;

    std::cout << "Differential pressure: "
              << reading.differentialPressurePa << " Pa\n"
              << "Indicated airspeed: " << reading.indicatedAirspeedMps
              << " m/s\n"
              << "True airspeed: " << reading.trueAirspeedMps << " m/s\n";
    return 0;
}