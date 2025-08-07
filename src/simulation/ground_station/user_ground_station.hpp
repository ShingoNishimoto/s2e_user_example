/**
 * @file user_ground_station.hpp
 * @brief An example of user defined ground station class
 */

#ifndef S2E_SIMULATION_USER_GROUND_STATION_USER_GROUND_STATION_HPP_
#define S2E_SIMULATION_USER_GROUND_STATION_USER_GROUND_STATION_HPP_

#include <components/real/communication/antenna.hpp>
#include <components/real/communication/ground_station_calculator.hpp>
#include <dynamics/dynamics.hpp>
#include <environment/global/global_environment.hpp>
#include <simulation/ground_station/ground_station.hpp>

#include "../spacecraft/user_satellite.hpp"

class UserGsComponents;

/**
 * @class UserGroundStation
 * @brief An example of user defined ground station class
 */
class UserGroundStation : public GroundStation {
 public:
  /**
   * @fn UserGroundStation
   * @brief Constructor
   */
  UserGroundStation(const SimulationConfiguration* configuration, const unsigned int ground_station_id);
  /**
   * @fn ~UserGroundStation
   * @brief Destructor
   */
  ~UserGroundStation();

  /**
   * @fn LogSetup
   * @brief Override function of LogSetup in GroundStation class
   */
  virtual void LogSetup(Logger& logger);
  /**
   * @fn Update
   * @brief Override function of Update in GroundStation class
   */
  virtual void Update(const EarthRotation& celestial_rotation, const UserSatellite& spacecraft);

 private:
  using GroundStation::Update;
  UserGsComponents* components_;  //!< Ground station related components
};

#endif  // S2E_SIMULATION_USER_GROUND_STATION_USER_GROUND_STATION_HPP_
