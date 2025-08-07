/**
 * @file user_satellite.hpp
 * @brief An example of user side spacecraft class
 */

#ifndef S2E_SIMULATION_SPACECRAFT_USER_SATELLITE_HPP_
#define S2E_SIMULATION_SPACECRAFT_USER_SATELLITE_HPP_

#include <simulation/spacecraft/spacecraft.hpp>
#include "user_components.hpp"

class UserComponents;

/**
 * @class UserSatellite
 * @brief An example of user side spacecraft class
 */
class UserSatellite : public Spacecraft
{
public:
  /**
   * @fn UserSatellite
   * @brief Constructor
   */
  UserSatellite(const SimulationConfiguration *simulation_configuration, const GlobalEnvironment *global_environment,
                const unsigned int spacecraft_id);

  /**
   * @fn GetInstalledComponents
   * @brief Get components installed on the spacecraft
   */
  inline const UserComponents& GetInstalledComponents() const { return *user_components_; }

private:
  UserComponents* user_components_;
};

#endif // S2E_SIMULATION_SPACECRAFT_USER_SATELLITE_HPP_

