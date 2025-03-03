/**
 * @file sample_components.hpp
 * @brief An example of user side components management installed on a spacecraft
 */

#ifndef S2E_SIMULATION_SPACECRAFT_USER_COMPONENTS_HPP_
#define S2E_SIMULATION_SPACECRAFT_USER_COMPONENTS_HPP_

#include <dynamics/dynamics.hpp>
#include <environment/global/global_environment.hpp>
#include <environment/local/local_environment.hpp>
#include <library/math/vector.hpp>
#include <simulation/spacecraft/installed_components.hpp>

// include for components
#include <components/real/cdh/on_board_computer.hpp>
#include <components/real/aocs/gyro_sensor.hpp>
#include <components/real/aocs/magnetometer.hpp>
#include <components/real/aocs/sun_sensor.hpp>
#include <components/real/aocs/magnetorquer.hpp>
#include <components/real/propulsion/simple_thruster.hpp>

class UserComponents : public InstalledComponents {
 public:
  UserComponents(const Dynamics *dynamics, Structure *structure, const LocalEnvironment *local_environment,
                 const GlobalEnvironment *global_environment, const SimulationConfiguration *configuration, ClockGenerator *clock_generator,
                 const unsigned int spacecraft_id);
  ~UserComponents();
  libra::Vector<3> GenerateForce_b_N();
  libra::Vector<3> GenerateTorque_b_Nm();
  void ComponentInterference() override;
  void LogSetup(Logger &logger) override;

  inline const GyroSensor& GetGyroSensor(void) const { return *gyro_sensor_; };
  inline const Magnetometer& GetMagnetometer(void) const { return *magnetometer_; };
  inline const SunSensor& GetSunSensorPZ(void) const { return *sun_sensor_pz_; };
  inline const SunSensor& GetSunSensorPY(void) const { return *sun_sensor_py_; };
  inline const SunSensor& GetSunSensorMZ(void) const { return *sun_sensor_mz_; };
  inline const SunSensor& GetSunSensorMY(void) const { return *sun_sensor_my_; };
  inline const SunSensor& GetSunSensorPX(void) const { return *sun_sensor_px_; };
  inline const SunSensor& GetSunSensorMX(void) const { return *sun_sensor_mx_; };
  inline const Magnetorquer& GetMTQ(void) const { return *mtq_; };
  inline const SimpleThruster& GetThrsuterPXPY(void) const { return *thruster_pxpy_; };
  inline const SimpleThruster& GetThrsuterMXPY(void) const { return *thruster_mxpy_; };
  inline const SimpleThruster& GetThrsuterMXMY(void) const { return *thruster_mxmy_; };
  inline const SimpleThruster& GetThrsuterPXMY(void) const { return *thruster_pxmy_; };

  inline void SetControlMagMoment(libra::Vector<3> mag_moment_c) { mtq_->SetOutputMagneticMoment_c_Am2(mag_moment_c); };
  inline void SetThrusterDuties(libra::Vector<4> thruster_duties) { thruster_pxpy_->SetDuty(thruster_duties[0]);
  thruster_mxpy_->SetDuty(thruster_duties[1]);
  thruster_mxmy_->SetDuty(thruster_duties[2]);
  thruster_pxmy_->SetDuty(thruster_duties[3]); };

 private:
  // Components
  OnBoardComputer *obc_;  //!< Onboard Computer
  GyroSensor* gyro_sensor_;  //!< Gyro Sensor
  Magnetometer* magnetometer_;  //!< Magnetometer
  SunSensor* sun_sensor_pz_;  //!< Sun Sensor PZ
  SunSensor* sun_sensor_py_;  //!< Sun Sensor PY
  SunSensor* sun_sensor_mz_;  //!< Sun Sensor MZ
  SunSensor* sun_sensor_my_;  //!< Sun Sensor MY
  SunSensor* sun_sensor_px_;  //!< Sun Sensor PX
  SunSensor* sun_sensor_mx_;  //!< Sun Sensor MX

  Magnetorquer* mtq_;  //!< Magnetorquer
  SimpleThruster* thruster_pxpy_;
  SimpleThruster* thruster_mxpy_;
  SimpleThruster* thruster_mxmy_;
  SimpleThruster* thruster_pxmy_;

  // States
  const SimulationConfiguration *configuration_;  //!< Simulation settings
  const Dynamics *dynamics_;                      //!< Dynamics information of the spacecraft
  Structure *structure_;                          //!< Structure information of the spacecraft
  const LocalEnvironment *local_environment_;     //!< Local environment information around the spacecraft
  const GlobalEnvironment *global_environment_;   //!< Global environment information
};

#endif  // S2E_SIMULATION_SPACECRAFT_USER_COMPONENTS_HPP_

