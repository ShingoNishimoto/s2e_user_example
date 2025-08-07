/**
 * @file user_ground_station_components.hpp
 * @brief An example of ground station related components list
 */

#ifndef S2E_SIMULATION_USER_GROUND_STATION_USER_GROUND_STATION_COMPONENTS_HPP_
#define S2E_SIMULATION_USER_GROUND_STATION_USER_GROUND_STATION_COMPONENTS_HPP_

#include <components/real/communication/antenna.hpp>
#include <components/real/communication/ground_station_calculator.hpp>

/**
 * @class UserGsComponents
 * @brief An example of ground station related components list class
 */
class UserGsComponents {
 public:
  /**
   * @fn UserGsComponents
   * @brief Constructor
   */
  UserGsComponents(const SimulationConfiguration* configuration);
  /**
   * @fn ~UserGsComponents
   * @brief Destructor
   */
  ~UserGsComponents();
  /**
   * @fn CompoLogSetUp
   * @brief Log setup for ground station components
   */
  void CompoLogSetUp(Logger& logger);

  // Getter
  /**
   * @fn GetAntenna
   * @brief Return antenna
   */
  inline Antenna* GetAntenna() const { return antenna_; }
  /**
   * @fn GetGsCalculator
   * @brief Return ground station calculator
   */
  inline GroundStationCalculator* GetGsCalculator() const { return gs_calculator_; }

 private:
  Antenna* antenna_;                              //!< Antenna on ground station
  GroundStationCalculator* gs_calculator_;        //!< Ground station calculation algorithm
  const SimulationConfiguration* configuration_;  //!< Simulation setting
};

#endif  // S2E_SIMULATION_USER_GROUND_STATION_USER_GROUND_STATION_COMPONENTS_HPP_
