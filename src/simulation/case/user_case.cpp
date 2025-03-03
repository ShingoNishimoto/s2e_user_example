/**
 * @file user_case.cpp
 * @brief Example of user defined simulation case
 */

#include "user_case.hpp"

UserCase::UserCase(const std::string initialise_base_file) : SimulationCase(initialise_base_file) {}

UserCase::~UserCase() { delete spacecraft_; }

void UserCase::InitializeTargetObjects() {
  // Instantiate the target of the simulation
  // `spacecraft_id` corresponds to the index of `spacecraft_file` in simulation_base.ini
  const int spacecraft_id = 0;
  spacecraft_ = new UserSatellite(&simulation_configuration_, global_environment_, spacecraft_id);

  // Register the log output
  spacecraft_->LogSetup(*(simulation_configuration_.main_logger_));

  IniAccess simulation_base_ini = IniAccess(simulation_configuration_.initialize_base_file_name_);
  const char* section = "SIMULATION_SETTINGS";
  std::string gnc_ini_file_name = simulation_base_ini.ReadString(section, "gnc_file");
  simulation_configuration_.main_logger_->CopyFileToLogDirectory(gnc_ini_file_name);
  IniAccess gnc_ini = IniAccess(gnc_ini_file_name);
  std::vector<double> target_dir_i_vec = gnc_ini.ReadVectorDouble("TARGET", "target_dir_i", 3);
  libra::Vector<3> target_dir_i;
  for (int i = 0; i < 3; i++)
    target_dir_i(i) = target_dir_i_vec.at(i);

  const Attitude& attitude = spacecraft_->GetDynamics().GetAttitude();
  attitude_determination_ = new AttitudeDetermination(attitude.GetInertiaTensor_b_kgm2(), global_environment_->GetSimulationTime().GetAttitudeUpdateInterval_s(), target_dir_i, spacecraft_->GetUserComponents(), spacecraft_->GetDynamics().GetAttitude());
  simulation_configuration_.main_logger_->AddLogList(attitude_determination_);

  attitude_controller_ = new AttitudeController(gnc_ini, spacecraft_->GetUserComponents(), attitude_determination_);
  simulation_configuration_.main_logger_->AddLogList(attitude_controller_);

  tohoku_gs_ = new TohokuGs(&simulation_configuration_, 1);
  tohoku_gs_->LogSetup(*(simulation_configuration_.main_logger_));
}

void UserCase::UpdateTargetObjects() {
  // Spacecraft Update
  spacecraft_->Update(&(global_environment_->GetSimulationTime()));
  // GS update
  tohoku_gs_->Update(global_environment_->GetCelestialInformation().GetEarthRotation(), *spacecraft_);

  // Calculate the target vector in LMN
  // libra::Vector<3> gs_position_i = tohoku_gs_->GetPosition_i_m();
  // libra::Vector<3> sc_position_i = spacecraft_->GetDynamics().GetOrbit().GetPosition_i_m();
  // libra::Vector<3> target_dir_i = (gs_position_i - sc_position_i).CalcNormalizedVector();
  // Use the fixed target direction
  static const libra::Vector<3> target_dir_i = attitude_determination_->GetTargetDirI();

  libra::Vector<3> sun_dir_i = (spacecraft_->GetLocalEnvironment().GetCelestialInformation().GetPositionFromSpacecraft_i_m("SUN")).CalcNormalizedVector();
  libra::Vector<3> earth_mag_dir_i = (spacecraft_->GetLocalEnvironment().GetGeomagneticField().GetGeomagneticField_i_nT()).CalcNormalizedVector();
  libra::Vector<3> m_i = earth_mag_dir_i;
  libra::Vector<3> n_i = (libra::OuterProduct(sun_dir_i, earth_mag_dir_i)).CalcNormalizedVector();
  libra::Vector<3> l_i = (libra::OuterProduct(m_i, n_i)).CalcNormalizedVector();
  libra::Matrix<3, 3> DCM_i2lmn;
  for (int i = 0; i < 3; i++) {
    DCM_i2lmn(0, i) = l_i(i);
    DCM_i2lmn(1, i) = m_i(i);
    DCM_i2lmn(2, i) = n_i(i);
  }
  libra::Vector<3> target_dir_lmn = DCM_i2lmn * target_dir_i;

  attitude_determination_->Update(global_environment_->GetSimulationTime(), target_dir_lmn);
  attitude_controller_->Update(global_environment_->GetSimulationTime().GetElapsedTime_s());

  // Add control moment
  spacecraft_->GetUserComponents().SetControlMagMoment(attitude_controller_->GetControlMagMomentC());
  spacecraft_->GetUserComponents().SetThrusterDuties(attitude_controller_->GetThrusterSwState());
}

std::string UserCase::GetLogHeader() const {
  std::string str_tmp = "";
  return str_tmp;
}

std::string UserCase::GetLogValue() const {
  std::string str_tmp = "";

  return str_tmp;
}