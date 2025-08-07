/**
 * @file user_ground_station.cpp
 * @brief An example of user defined ground station class
 */

#include "user_ground_station.hpp"

#include "user_ground_station_components.hpp"

UserGroundStation::UserGroundStation(const SimulationConfiguration* configuration, const unsigned int ground_station_id)
    : GroundStation(configuration, ground_station_id) {
  components_ = new UserGsComponents(configuration);
}

UserGroundStation::~UserGroundStation() { delete components_; }

void UserGroundStation::LogSetup(Logger& logger) {
  GroundStation::LogSetup(logger);
  components_->CompoLogSetUp(logger);
}

void UserGroundStation::Update(const EarthRotation& celestial_rotation, const UserSatellite& spacecraft) {
  GroundStation::Update(celestial_rotation, spacecraft);
  // components_->GetGsCalculator()->Update(spacecraft, spacecraft.GetInstalledComponents().GetAntenna(), *this, *(components_->GetAntenna()));
}
