/**
 * @file ground_station.hpp
 * @brief Base class of ground station
 */

#ifndef S2E_SIMULATION_GROUND_STATION_TOHOKU_GS_HPP_
#define S2E_SIMULATION_GROUND_STATION_TOHOKU_GS_HPP_

#include <simulation/ground_station/ground_station.hpp>
#include "../spacecraft/user_satellite.hpp"

class TohokuGs : public GroundStation {
public:
  TohokuGs(SimulationConfiguration* config, int gs_id);
  ~TohokuGs();

private:
};

#endif  // S2E_SIMULATION_GROUND_STATION_TOHOKU_GS_HPP_
