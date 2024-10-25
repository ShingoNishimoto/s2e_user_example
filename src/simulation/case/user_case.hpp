/**
 * @file user_case.hpp
 * @brief Example of user defined simulation case
 */

#ifndef S2E_SIMULATION_CASE_USER_CASE_HPP_
#define S2E_SIMULATION_CASE_USER_CASE_HPP_

#include <./simulation/case/simulation_case.hpp>

#include "../spacecraft/user_satellite.hpp"
#include "../GNC/attitude_determination.hpp"
#include "../GNC/attitude_controller.hpp"
#include "../ground_station/TOHOKU_gs.hpp"

/**
 * @class UserCase
 * @brief An example of user defined simulation case
 */
class UserCase : public SimulationCase {
 public:
  /**
   * @fn UserCase
   * @brief Constructor
   */
  UserCase(const std::string initialise_base_file);
  /**
   * @fn ~UserCase
   * @brief Destructor
   */
  virtual ~UserCase();

  /**
   * @fn GetLogHeader
   * @brief Override function of GetLogHeader
   */
  virtual std::string GetLogHeader() const;
  /**
   * @fn GetLogValue
   * @brief Override function of GetLogValue
   */
  virtual std::string GetLogValue() const;

 private:
  UserSatellite *spacecraft_;  //!< Instance of spacecraft
  AttitudeDetermination* attitude_determination_;
  AttitudeController* attitude_controller_;
  TohokuGs *tohoku_gs_;

  /**
   * @fn InitializeTargetObjects
   * @brief Override function of InitializeTargetObjects in SimulationCase
   */
  void InitializeTargetObjects();

  /**
   * @fn UpdateTargetObjects
   * @brief Override function of Main in SimulationCase
   */
  void UpdateTargetObjects() override;
};

#endif  // S2E_SIMULATION_CASE_USER_CASE_HPP_
