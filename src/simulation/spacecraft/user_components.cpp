/**
 * @file user_components.cpp
 * @brief An example of user side components management installed on a spacecraft
 */

#include "user_components.hpp"

#include <library/initialize/initialize_file_access.hpp>
#include <library/utilities/macros.hpp>

UserComponents::UserComponents(const Dynamics *dynamics, Structure *structure, const LocalEnvironment *local_environment,
                               const GlobalEnvironment *global_environment, const SimulationConfiguration *configuration,
                               ClockGenerator *clock_generator, const unsigned int spacecraft_id)
    : configuration_(configuration),
      dynamics_(dynamics),
      structure_(structure),
      local_environment_(local_environment),
      global_environment_(global_environment) {
  // These variables are unused because this is a sample code.
  // UNUSED(spacecraft_id);
  // UNUSED(configuration_);
  // UNUSED(dynamics_);
  UNUSED(structure_);
  // UNUSED(local_environment_);
  // UNUSED(global_environment_);

  IniAccess ini_access = IniAccess(configuration->spacecraft_file_list_[spacecraft_id]);

  // Component instances
  obc_ = new OnBoardComputer(clock_generator);

  std::string gyro_ini_path = ini_access.ReadString("COMPONENT_FILES", "gyro_sensor");
  configuration_->main_logger_->CopyFileToLogDirectory(gyro_ini_path);
  IniAccess ini_sim = IniAccess(configuration->initialize_base_file_name_);
  const double component_update_step_s = ini_sim.ReadDouble("TIME", "component_update_period_s");
  gyro_sensor_ = new GyroSensor(InitGyroSensor(clock_generator, 1, gyro_ini_path, component_update_step_s, dynamics_));

  std::string mag_sensor_ini_path = ini_access.ReadString("COMPONENT_FILES", "mag_sensor");
  configuration_->main_logger_->CopyFileToLogDirectory(mag_sensor_ini_path);
  magnetometer_ = new Magnetometer(InitMagnetometer(clock_generator, 1, mag_sensor_ini_path, component_update_step_s, &(local_environment_->GetGeomagneticField())));

  std::string sun_sensor_ini_path = ini_access.ReadString("COMPONENT_FILES", "sun_sensor");
  configuration_->main_logger_->CopyFileToLogDirectory(sun_sensor_ini_path);
  sun_sensor_pz_ = new SunSensor(InitSunSensor(clock_generator, 1, sun_sensor_ini_path, &(local_environment_->GetSolarRadiationPressure()), &(local_environment_->GetCelestialInformation())));
  sun_sensor_py_ = new SunSensor(InitSunSensor(clock_generator, 2, sun_sensor_ini_path, &(local_environment_->GetSolarRadiationPressure()), &(local_environment_->GetCelestialInformation())));
  sun_sensor_mz_ = new SunSensor(InitSunSensor(clock_generator, 3, sun_sensor_ini_path, &(local_environment_->GetSolarRadiationPressure()), &(local_environment_->GetCelestialInformation())));
  sun_sensor_my_ = new SunSensor(InitSunSensor(clock_generator, 4, sun_sensor_ini_path, &(local_environment_->GetSolarRadiationPressure()), &(local_environment_->GetCelestialInformation())));
  sun_sensor_px_ = new SunSensor(InitSunSensor(clock_generator, 5, sun_sensor_ini_path, &(local_environment_->GetSolarRadiationPressure()), &(local_environment_->GetCelestialInformation())));
  sun_sensor_mx_ = new SunSensor(InitSunSensor(clock_generator, 6, sun_sensor_ini_path, &(local_environment_->GetSolarRadiationPressure()), &(local_environment_->GetCelestialInformation())));

  std::string mtq_ini_path = ini_access.ReadString("COMPONENT_FILES", "magnetorquer");
  configuration_->main_logger_->CopyFileToLogDirectory(mtq_ini_path);
  mtq_ = new Magnetorquer(InitMagnetorquer(clock_generator, 1, mtq_ini_path, component_update_step_s, &(local_environment_->GetGeomagneticField())));

  std::string thruster_ini_path = ini_access.ReadString("COMPONENT_FILES", "thruster");
  configuration_->main_logger_->CopyFileToLogDirectory(thruster_ini_path);
  thruster_pxpy_ = new SimpleThruster(InitSimpleThruster(clock_generator, 1, thruster_ini_path, structure_, dynamics_));
  thruster_mxpy_ = new SimpleThruster(InitSimpleThruster(clock_generator, 2, thruster_ini_path, structure_, dynamics_));
  thruster_mxmy_ = new SimpleThruster(InitSimpleThruster(clock_generator, 3, thruster_ini_path, structure_, dynamics_));
  thruster_pxmy_ = new SimpleThruster(InitSimpleThruster(clock_generator, 4, thruster_ini_path, structure_, dynamics_));
}

UserComponents::~UserComponents() {
  // OBC must be deleted the last since it has com ports
  delete obc_;
  delete gyro_sensor_;
  delete magnetometer_;
  delete sun_sensor_pz_;
  delete sun_sensor_py_;
  delete sun_sensor_mz_;
  delete sun_sensor_my_;
  delete sun_sensor_px_;
  delete sun_sensor_mx_;
  delete mtq_;
  delete thruster_pxpy_;
  delete thruster_mxpy_;
  delete thruster_mxmy_;
  delete thruster_pxmy_;
}

Vector<3> UserComponents::GenerateForce_b_N() {
  // There is no orbit control component, so it remains 0
  Vector<3> force_b_N(0.0);
  force_b_N += thruster_pxpy_->GetOutputThrust_b_N();
  force_b_N += thruster_mxpy_->GetOutputThrust_b_N();
  force_b_N += thruster_mxmy_->GetOutputThrust_b_N();
  force_b_N += thruster_pxmy_->GetOutputThrust_b_N();
  return force_b_N;
}

Vector<3> UserComponents::GenerateTorque_b_Nm() {
  Vector<3> torque_b_Nm(0.0);
  torque_b_Nm += mtq_->GetOutputTorque_b_Nm();
  torque_b_Nm += thruster_pxpy_->GetOutputTorque_b_Nm();
  torque_b_Nm += thruster_mxpy_->GetOutputTorque_b_Nm();
  torque_b_Nm += thruster_mxmy_->GetOutputTorque_b_Nm();
  torque_b_Nm += thruster_pxmy_->GetOutputTorque_b_Nm();
  return torque_b_Nm;
}

void UserComponents::ComponentInterference() {
}

void UserComponents::LogSetup(Logger &logger) {
  // Users can set log output when they need component log
  logger.AddLogList(gyro_sensor_);
  logger.AddLogList(magnetometer_);
  logger.AddLogList(sun_sensor_pz_);
  logger.AddLogList(sun_sensor_py_);
  logger.AddLogList(sun_sensor_mz_);
  logger.AddLogList(sun_sensor_my_);
  logger.AddLogList(sun_sensor_px_);
  logger.AddLogList(sun_sensor_mx_);
  logger.AddLogList(mtq_);
  logger.AddLogList(thruster_pxpy_);
  logger.AddLogList(thruster_mxpy_);
  logger.AddLogList(thruster_mxmy_);
  logger.AddLogList(thruster_pxmy_);
}
