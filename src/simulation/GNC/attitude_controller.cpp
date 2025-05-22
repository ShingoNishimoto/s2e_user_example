/**
 * @file attitude_controller.hpp
 * @brief An example of user side spacecraft class
 */

#include "attitude_controller.hpp"
#include <library/math/constants.hpp>
#include <library/math/s2e_math.hpp>

// #define DEBUG
#define HOKUSHIN

AttitudeController::AttitudeController(IniAccess gnc_ini, const UserComponents& components, AttitudeDetermination* attitude_determination):
  attitude_determination_(attitude_determination),
  prescalar_(gnc_ini.ReadDouble("CONTROL", "prescalar")),
  is_valid_(gnc_ini.ReadBoolean("CONTROL", "is_valid"))
{
  mtq_ = &(components.GetMTQ());
  magnetometer_ = &(components.GetMagnetometer());
  thruster_pxpy_ = &(components.GetThrsuterPXPY());
  thruster_mxpy_ = &(components.GetThrsuterMXPY());
  thruster_mxmy_ = &(components.GetThrsuterMXMY());
  thruster_pxmy_ = &(components.GetThrsuterPXMY());

  current_time_s_ = 0.0;

  gnc_ini.ReadVector("CONTROL", "P_gain", K_P_);
  gnc_ini.ReadVector("CONTROL", "D_gain", K_D_);
  gnc_ini.ReadVector("CONTROL", "P_omega", K_omega_);
  gnc_ini.ReadVector("CONTROL", "I_gain", K_I_);

  gnc_ini.ReadVector("TARGET", "antenna_dir_b", ant_dir_b_);
  gnc_ini.ReadVector("TARGET", "target_angular_velocity_b", target_angular_velocity_b_rad_s_);

  control_mag_moment_c_ = libra::Vector<3>(0.0);
  T_P_ = libra::Vector<3>(0.0);
  T_D_ = libra::Vector<3>(0.0);
  T_I_ = libra::Vector<3>(0.0);
  T_omega_ = libra::Vector<3>(0.0);

  thruster_sw_states_ = libra::Vector<4>(0.0);
}

AttitudeController::~AttitudeController()
{
}

std::string AttitudeController::GetLogHeader() const {
  std::string str_tmp = "";

  str_tmp += WriteVector("control_mag_moment", "c", "Am^2", 3);
  str_tmp += WriteVector("i_zg", "b", "", 3);
  str_tmp += WriteVector("T_P", "b", "Nm", 3);
  str_tmp += WriteVector("T_D", "b", "Nm", 3);
  str_tmp += WriteVector("T_I", "b", "Nm", 3);
  str_tmp += WriteVector("T_omega", "b", "Nm", 3);
  str_tmp += WriteVector("T_total", "b", "Nm", 3);
  str_tmp += WriteScalar("Diff angle", "deg");
  str_tmp += WriteVector("Thruster sw state", "", "", 4);

  return str_tmp;
}

std::string AttitudeController::GetLogValue() const {
  std::string str_tmp = "";

  str_tmp += WriteVector(control_mag_moment_c_);
  libra::Vector<3> i_zg = libra::OuterProduct(ant_dir_b_, attitude_determination_->GetTargetDirB());
  str_tmp += WriteVector(i_zg);
  str_tmp += WriteVector(T_P_);
  str_tmp += WriteVector(T_D_);
  str_tmp += WriteVector(T_I_);
  str_tmp += WriteVector(T_omega_);
  str_tmp += WriteVector(T_total_);
  double cos_theta_e = libra::InnerProduct(ant_dir_b_, attitude_determination_->GetTargetDirB());
  double theta_e = (cos_theta_e > 1) ? 0 : (cos_theta_e < -1) ? libra::pi : acos(cos_theta_e);
  str_tmp += WriteScalar(libra::rad_to_deg * theta_e);
  str_tmp += WriteVector(thruster_sw_states_);

  return str_tmp;
}

// TODO: make function for MTQ and thruster and chose simply.
void AttitudeController::Update(const double end_time_s)
{
  if (!is_valid_) return;

  static int count = 0;
  count++;
  if (count % prescalar_ != 0) return;
  count = 0;

  if (!attitude_determination_->GetIsValid())
  {
    return;
  }

  libra::Vector<3> i_zg = libra::OuterProduct(ant_dir_b_, attitude_determination_->GetTargetDirB());
  double i_zg_norm = i_zg.CalcNorm();
  if (i_zg_norm == 0)
    i_zg = libra::Vector<3>{0};
  else
    i_zg /= i_zg_norm;

  double cos_theta_e = libra::InnerProduct(ant_dir_b_, attitude_determination_->GetTargetDirB());
  #ifndef HOKUSHIN
  // double theta_e = i_zg_norm + K_omega_ * libra::InnerProduct(i_zg, d_omeaga_b);
  // double theta_e = (i_zg_norm > 1e-2) ? i_zg_norm : 0;
  double theta_e = (cos_theta_e > 1) ? 0 : (cos_theta_e < -1) ? libra::pi : acos(cos_theta_e);
  // // Convergence
  // static bool converged = false;
  // static unsigned int converge_count = 0;
  // if (theta_e < libra::deg_to_rad * 30)
  //   converge_count++;
  // else
  //   converge_count = 0;

  // // Continue for 2000 sec FIXME: it depends on update frequency
  // if (converge_count > 2e4)
  //   converged = true;
  // else
  //   converged = false;

  static double prev_theta_e = theta_e;
  double theta_e_dot = (theta_e - prev_theta_e) / (end_time_s - current_time_s_);
  prev_theta_e = theta_e;
  // Clip
  const double max_single_step_error_angle_rad = libra::deg_to_rad * 5;
  if (theta_e > max_single_step_error_angle_rad)
    theta_e = max_single_step_error_angle_rad;

  for (int i = 0; i < 3; i++)
    T_P_(i) = K_P_(i) * theta_e * i_zg(i);
#else
  if (cos_theta_e > 1) cos_theta_e = 1;
  if (cos_theta_e < 1) cos_theta_e = -1;
  double cos_theta_2 = sqrt((1 + cos_theta_e) / 2);
  double sin_theta_2 = sqrt((1 - cos_theta_e) / 2);
  libra::Quaternion q_b2t(sin_theta_2 * i_zg(0), sin_theta_2 * i_zg(1), sin_theta_2 * i_zg(2), cos_theta_2);
  for (int i = 0; i < 3; i++)
    T_P_(i) = K_P_(i) * q_b2t[i];
#endif // HOKUSHIN

  libra::Vector<3> target_omega_b = target_angular_velocity_b_rad_s_;
  // libra::Vector<3> target_omega_b = converged ? target_angular_velocity_b_rad_s_ : libra::Vector<3>(0);

  // D control of attitude
  // Clip derivative of d_theta
  const double max_single_step_error_angle_rate_rad_s = libra::deg_to_rad * 0.5;
#ifndef HOKUSHIN
  if (theta_e_dot != 0) {
    if (theta_e_dot > max_single_step_error_angle_rate_rad_s)
      theta_e_dot = max_single_step_error_angle_rate_rad_s;
    else if (theta_e_dot < -max_single_step_error_angle_rate_rad_s)
      theta_e_dot = -max_single_step_error_angle_rate_rad_s;
    for (int i = 0; i < 3; i++)
      T_D_(i) = K_D_(i) * theta_e_dot * i_zg(i);
  }
#endif // HOKUSHIN

  libra::Vector<3> d_omeaga_b = target_omega_b - attitude_determination_->GetAngularVelocity_b_rad_s();
#ifndef HOKUSHIN
  // Clip
  const double max_single_step_error_angular_velocity_rad_s = libra::deg_to_rad * 0.1;
  double d_omega_norm = d_omeaga_b.CalcNorm();
  if (d_omega_norm > max_single_step_error_angular_velocity_rad_s)
    d_omeaga_b *= max_single_step_error_angular_velocity_rad_s / d_omega_norm;
#endif // HOKUSHIN
    for (int i = 0; i < 3; i++)
    T_omega_(i) = K_omega_(i) * d_omeaga_b(i);
  // if (d_omeaga_b.CalcNorm() < 1e-3)
  //   M_D_ = libra::Vector<3>(0.0);

#ifndef HOKUSHIN
  // TODO: Check the limit
  for (int i = 0; i < 3; i++)
    T_I_(i) += K_I_(i) * (end_time_s - current_time_s_) * theta_e * i_zg(i);
  current_time_s_ = end_time_s;
#endif // HOKUSHIN

#ifndef DEBUG
  T_total_ = T_P_ + T_D_ + T_omega_ + T_I_;
#else
  T_total_[0] = 0.0;
  T_total_[1] =-1.0;
  T_total_[2] = 1.0;
#endif // DEBUG
  UpdateMTQController();
  // UpdateThrusterController();
}

void AttitudeController::UpdateMTQController(void) {
  // Assume the component and body frame is the same.
  const libra::Vector<3> B_b = magnetometer_->GetMeasuredMagneticField_c_nT();
  const double geo_mag_norm = B_b.CalcNorm();
  // By cross product
  control_mag_moment_c_ = 1.0 / (geo_mag_norm * geo_mag_norm * 1e-9) * libra::OuterProduct(B_b, T_total_);

  double torque_scaling_factor = 1.0;
  const double T_total_norm = T_total_.CalcNorm();
  double cos_T_B = libra::InnerProduct(T_total_, B_b) / (T_total_norm * geo_mag_norm);
  // if (cos_T_B > 0.7)
  //   torque_scaling_factor = 0.0;

  // By limiting T to only l and n direction to reduce the error of Torque
  // libra::Vector<3> l_b = attitude_determination_->GetLBody();
  // libra::Vector<3> m_b = attitude_determination_->GetMBody();
  // libra::Vector<3> n_b = attitude_determination_->GetNBody();

  // double T_l = libra::InnerProduct(l_b, T_total_);
  // double T_n = libra::InnerProduct(n_b, T_total_);
  // control_mag_moment_c_ = 1e-3 / (geo_mag_norm * 1e-9) * (-T_l * l_b + T_n * n_b);

  // Scaling, or clipping is better?
  const double magmoment_limit_abs = 0.093; // FIXME: avoid magic number here...
#ifndef HOKUSHIN
  double max_moment_abs = 0.0;
  for (int i = 0; i < 3; i++) {
    if (fabs(control_mag_moment_c_(i)) > max_moment_abs)
      max_moment_abs = fabs(control_mag_moment_c_(i));
  }
  if (max_moment_abs > magmoment_limit_abs) {
    control_mag_moment_c_ *= magmoment_limit_abs / max_moment_abs;
    T_total_ *= magmoment_limit_abs / max_moment_abs;
  }
#else
  for (int i = 0; i < 3; i++) {
    if (control_mag_moment_c_(i) > magmoment_limit_abs) control_mag_moment_c_(i) = magmoment_limit_abs;
    if (control_mag_moment_c_(i) < -magmoment_limit_abs) control_mag_moment_c_(i) = -magmoment_limit_abs;
  }
#endif // HOKUSHIN
  control_mag_moment_c_ *= torque_scaling_factor;
  T_total_ *= torque_scaling_factor;

  // Cross product error check
  // libra::Vector<3> T_real = libra::OuterProduct(control_mag_moment_c_, 1e-9 * B_b); // Nm
  // // Adjust threshold based on the convergence status.
  // const double torque_diff_max = (i_zg_norm > 0.3) ? 5e-6 : 1e-6; // Nm

  // for (int i = 0; i < 3; i++) {
  //   // if (fabs(T_real(i) - T_total_(i)) > torque_diff_max) {
  //   // When the error is more than 60% of designed torque
  //   if (fabs(T_real(i) - T_total_(i)) > 0.6 * T_total_norm) {
  //     control_mag_moment_c_ = libra::Vector<3>(0.0);
  //     T_total_ = libra::Vector<3>(0.0);
  //     break;
  //   }
  // }

  // Vector error
  /*
  if ((T_real - T_total_).CalcNorm() > 0.3 * T_total_norm) {
    control_mag_moment_c_ = libra::Vector<3>(0.0);
    T_total_ = libra::Vector<3>(0.0);
  }
  */
}

void AttitudeController::UpdateThrusterController(void) {
  // The switch states of thrusters. F: OFF, T: ON
  enum class SwitchPattern : uint8_t {
    FFFF,
    TFFF,
    FTFF,
    FFTF,
    FFFT,
    TTFF,
    TFTF,
    TFFT,
    FTTF,
    FTFT,
    FFTT,
    TTTF,
    TTFT,
    TFTT,
    FTTT,
    TTTT,
    MAX
  };

  enum class Axis : uint8_t {
    X,
    Y,
    Z,
    MAX
  };

  static libra::Matrix<16, 4> select_table;
  select_table[0][0] = 0; select_table[0][1] = 0; select_table[0][2] = 0; select_table[0][3] = 0;
  select_table[1][0] = 1; select_table[1][1] = 0; select_table[1][2] = 0; select_table[1][3] = 0;
  select_table[2][0] = 0; select_table[2][1] = 1; select_table[2][2] = 0; select_table[2][3] = 0;
  select_table[3][0] = 0; select_table[3][1] = 0; select_table[3][2] = 1; select_table[3][3] = 0;
  select_table[4][0] = 0; select_table[4][1] = 0; select_table[4][2] = 0; select_table[4][3] = 1;
  select_table[5][0] = 1; select_table[5][1] = 1; select_table[5][2] = 0; select_table[5][3] = 0;
  select_table[6][0] = 1; select_table[6][1] = 0; select_table[6][2] = 1; select_table[6][3] = 0;
  select_table[7][0] = 1; select_table[7][1] = 0; select_table[7][2] = 0; select_table[7][3] = 1;
  select_table[8][0] = 0; select_table[8][1] = 1; select_table[8][2] = 1; select_table[8][3] = 0;
  select_table[9][0] = 0; select_table[9][1] = 1; select_table[9][2] = 0; select_table[9][3] = 1;
  select_table[10][0] = 0; select_table[10][1] = 0; select_table[10][2] = 1; select_table[10][3] = 1;
  select_table[11][0] = 1; select_table[11][1] = 1; select_table[11][2] = 1; select_table[11][3] = 0;
  select_table[12][0] = 1; select_table[12][1] = 1; select_table[12][2] = 0; select_table[12][3] = 1;
  select_table[13][0] = 1; select_table[13][1] = 0; select_table[13][2] = 1; select_table[13][3] = 1;
  select_table[14][0] = 0; select_table[14][1] = 1; select_table[14][2] = 1; select_table[14][3] = 1;
  select_table[15][0] = 1; select_table[15][1] = 1; select_table[15][2] = 1; select_table[15][3] = 1;

  static libra::Vector<16, libra::Vector<3>> torque_direction_table;
  torque_direction_table[0][0] = 0.0000; torque_direction_table[0][1] = 0.0000; torque_direction_table[0][2] = 0.0000;
  torque_direction_table[1][0] =-0.9773; torque_direction_table[1][1] = 0.0729; torque_direction_table[1][2] = 0.1990;
  torque_direction_table[2][0] =-0.9773; torque_direction_table[2][1] =-0.0729; torque_direction_table[2][2] =-0.1990;
  torque_direction_table[3][0] = 0.9773; torque_direction_table[3][1] =-0.0729; torque_direction_table[3][2] = 0.1990;
  torque_direction_table[4][0] = 0.9773; torque_direction_table[4][1] = 0.0729; torque_direction_table[4][2] =-0.1990;
  torque_direction_table[5][0] =-1.0000; torque_direction_table[5][1] = 0.0000; torque_direction_table[5][2] = 0.0000;
  torque_direction_table[6][0] = 0.0000; torque_direction_table[6][1] = 0.0000; torque_direction_table[6][2] = 1.0000;
  torque_direction_table[7][0] = 0.0000; torque_direction_table[7][1] = 1.0000; torque_direction_table[7][2] = 0.0000;
  torque_direction_table[8][0] = 0.0000; torque_direction_table[8][1] =-1.0000; torque_direction_table[8][2] = 0.0000;
  torque_direction_table[9][0] = 0.0000; torque_direction_table[9][1] = 0.0000; torque_direction_table[9][2] =-1.0000;
  torque_direction_table[10][0] = 1.0000; torque_direction_table[10][1] = 0.0000; torque_direction_table[10][2] = 0.0000;
  torque_direction_table[11][0] =-0.9773; torque_direction_table[11][1] =-0.0729; torque_direction_table[11][2] = 0.1990;
  torque_direction_table[12][0] =-0.9773; torque_direction_table[12][1] = 0.0729; torque_direction_table[12][2] =-0.1990;
  torque_direction_table[13][0] = 0.9773; torque_direction_table[13][1] = 0.0729; torque_direction_table[13][2] = 0.1990;
  torque_direction_table[14][0] = 0.9773; torque_direction_table[14][1] =-0.0729; torque_direction_table[14][2] =-0.1990;
  torque_direction_table[15][0] = 0.0000; torque_direction_table[15][1] = 0.0000; torque_direction_table[15][2] = 0.0000;

  // [Nm] If the control torque is less than it, ignore.
  static libra::Vector<3> min_torque_to_control;
  min_torque_to_control[0] = 0.3 * 1.4e-4;
  min_torque_to_control[1] = 0.3 * 1.0e-5;
  min_torque_to_control[2] = 0.3 * 3.0e-5;

  libra::Vector<3> T_desired_normalized(0.0);
  T_desired_normalized = T_total_.CalcNormalizedVector();
  // TODO: find the maximum torque axis. Then chose proper one.
  double max_abs = 0;
  uint8_t max_abs_axis = static_cast<uint8_t>(Axis::MAX);
  for (uint8_t i = 0; i < static_cast<uint8_t>(Axis::MAX); i++) {
    if (fabs(T_desired_normalized[i]) > max_abs) {
      max_abs = fabs(T_desired_normalized[i]);
      max_abs_axis = i;
    }
  }

  uint8_t index = static_cast<uint8_t>(SwitchPattern::FFFF);
  if (fabs(T_total_[max_abs_axis]) < min_torque_to_control[max_abs_axis])
    index = static_cast<uint8_t>(SwitchPattern::FFFF);
  else {
    double max_dot = 0;
    for (uint8_t i = 0; i < static_cast<uint8_t>(SwitchPattern::MAX); i++) {
      if (libra::InnerProduct(T_desired_normalized, torque_direction_table[i]) > max_dot) {
        max_dot = libra::InnerProduct(T_desired_normalized, torque_direction_table[i]);
        index = i;
      }
    }
  }

#ifdef DEBUG
  std::cout << "[Debug] i = " << static_cast<int>(index) << std::endl;
#endif // DEBUG

// set 0 or 1 based on the value
  for (int i = 0; i < 4; i++) {
    thruster_sw_states_[i] = select_table[index][i];
  }
}
