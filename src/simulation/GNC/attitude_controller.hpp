/**
 * @file attitude_controller.hpp
 * @brief An example of user side spacecraft class
 */

#ifndef S2E_SIMULATION_SPACECRAFT_ATTITUDE_CONTROLLER_HPP_
#define S2E_SIMULATION_SPACECRAFT_ATTITUDE_CONTROLLER_HPP_

#include <library/logger/loggable.hpp>
#include "../spacecraft/user_satellite.hpp"
#include "attitude_determination.hpp"
#include <map>

/**
 * @class AttitudeController
 * @brief Attitude control class
 */
class AttitudeController : public ILoggable
{
public:
  /**
   * @fn AttitudeController
   * @brief Constructor
   */
  AttitudeController(IniAccess gnc_ini, const UserComponents& components, AttitudeDetermination* attitude_determination);
  ~AttitudeController();

  // Override ILoggable
  /**
  * @fn GetLogHeader
  * @brief Override GetLogHeader function of ILoggable
  */
  std::string GetLogHeader() const override;
  /**
   * @fn GetLogValue
   * @brief Override GetLogValue function of ILoggable
   */
  std::string GetLogValue() const override;

  void Update(const double end_time_s);

  inline const libra::Vector<3> GetControlMagMomentC(void) const { return control_mag_moment_c_; };
  inline const libra::Vector<4> GetThrusterSwState(void) const { return thruster_sw_states_; };

private:
  AttitudeDetermination* attitude_determination_;
  const Magnetorquer* mtq_;
  const Magnetometer* magnetometer_;
  const SimpleThruster* thruster_pxpy_;
  const SimpleThruster* thruster_mxpy_;
  const SimpleThruster* thruster_mxmy_;
  const SimpleThruster* thruster_pxmy_;
  libra::Vector<3> ant_dir_b_;
  libra::Vector<3> target_angular_velocity_b_rad_s_;

  libra::Vector<3> K_P_;
  libra::Vector<3> K_D_;
  libra::Vector<3> K_omega_;
  libra::Vector<3> K_I_;
  double current_time_s_;
  const int prescalar_;
  libra::Vector<3> control_mag_moment_c_;
  libra::Vector<3> T_P_;
  libra::Vector<3> T_D_;
  libra::Vector<3> T_I_;
  libra::Vector<3> T_omega_;
  libra::Vector<3> T_total_;
  libra::Vector<4> thruster_sw_states_;
  bool is_valid_;

  void UpdateMTQController(void);
  void UpdateThrusterController(void);
};

#endif // S2E_SIMULATION_SPACECRAFT_ATTITUDE_CONTROLLER_HPP_

