/**
 * @file user_satellite.cpp
 * @brief An example of user side spacecraft class
 */

#include "user_satellite.hpp"
#include "user_components.hpp"

UserSatellite::UserSatellite(const SimulationConfiguration *simulation_configuration, const GlobalEnvironment *global_environment,
                             const unsigned int spacecraft_id)
    : Spacecraft(simulation_configuration, global_environment, spacecraft_id) {
  user_components_ =
      new UserComponents(dynamics_, structure_, local_environment_, global_environment, simulation_configuration, &clock_generator_, spacecraft_id);
  components_ = user_components_;
}

UserSatellite::~UserSatellite() {
  // delete components_;
}

void UserSatellite::LogSetup(Logger& logger) {
  dynamics_->LogSetup(logger);
  local_environment_->LogSetup(logger);
  disturbances_->LogSetup(logger);
  components_->LogSetup(logger);
}

void UserSatellite::Update(const SimulationTime* simulation_time) {
  Spacecraft::Update(simulation_time);
}
