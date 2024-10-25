/**
 * @file attitude_determination.hpp
 * @brief An example of user side spacecraft class
 */

#include "attitude_determination.hpp"

AttitudeDetermination::AttitudeDetermination(const libra::Matrix<3, 3>& inertia_tensor_kgm2, const double propagation_step_s, const libra::Vector<3>& target_dir_i, const UserComponents& components, const Attitude& attitude):
  Attitude(inertia_tensor_kgm2, "attitude_determination"),
  target_dir_i_(target_dir_i),
  is_valid_(false)
{
  attitude_true_ = &attitude;
  gyro_sensor_ = &(components.GetGyroSensor());
  magnetometer_ = &(components.GetMagnetometer());
  sun_sensors_(0) = &(components.GetSunSensorPZ());
  sun_sensors_(1) = &(components.GetSunSensorPY());
  sun_sensors_(2) = &(components.GetSunSensorMZ());
  sun_sensors_(3) = &(components.GetSunSensorMY());
  sun_sensors_(4) = &(components.GetSunSensorPX());
  sun_sensors_(5) = &(components.GetSunSensorMX());

  propagation_step_s_ = propagation_step_s;
  current_propagation_time_s_ = 0.0;
  previous_inertia_tensor_kgm2_ = inertia_tensor_kgm2_;
  inverse_inertia_tensor_ = CalcInverseMatrix(inertia_tensor_kgm2_);
  torque_inertia_tensor_change_b_Nm_ = libra::Vector<3>(0.0);
  CalcAngularMomentum();
}

AttitudeDetermination::~AttitudeDetermination()
{
}

std::string AttitudeDetermination::GetLogHeader() const {
  std::string str_tmp = "";

  str_tmp += WriteQuaternion("q_est", "i2b");
  str_tmp += WriteVector("omega_est", "b", "rad/s", 3);
  str_tmp += WriteQuaternion("d_q", "i2b");
  str_tmp += WriteVector("d_omega", "b", "rad/s", 3);
  str_tmp += WriteVector("g_true", "lmn", "", 3);
  str_tmp += WriteVector("g_est", "b", "", 3);
  str_tmp += WriteVector("sun_dir_est", "b", "", 3);
  str_tmp += WriteScalar("attitude_is_valid", "");

  return str_tmp;
}

std::string AttitudeDetermination::GetLogValue() const {
  std::string str_tmp = "";

  str_tmp += WriteQuaternion(quaternion_i2b_);
  str_tmp += WriteVector(angular_velocity_b_rad_s_);
  str_tmp += WriteQuaternion(quaternion_i2b_ * attitude_true_->GetQuaternion_i2b().Conjugate());
  str_tmp += WriteVector(angular_velocity_b_rad_s_ - attitude_true_->GetAngularVelocity_b_rad_s());
  if (target_vectors_lmn_.rbegin() != target_vectors_lmn_.rend())
    str_tmp += WriteVector(target_vectors_lmn_.rbegin()->second);
  str_tmp += WriteVector(target_dir_b_);
  str_tmp += WriteVector(sun_dir_b_);
  str_tmp += WriteScalar(is_valid_);

  return str_tmp;
}

// FIXME: no need to always propagate q_i2b, only need when sun sensor or mag sensor is not available
void AttitudeDetermination::Propagate(const double end_time_s) {
  while (end_time_s - current_propagation_time_s_ - propagation_step_s_ > 1.0e-6) {
    RungeKuttaOneStep(current_propagation_time_s_, propagation_step_s_);
    current_propagation_time_s_ += propagation_step_s_;
  }
  RungeKuttaOneStep(current_propagation_time_s_, end_time_s - current_propagation_time_s_);

  // Update information
  current_propagation_time_s_ = end_time_s;
  // FIXME: not use below due to the inertia_tensor bug.
  // previous_inertia_tensor_kgm2_ = inertia_tensor_kgm2_;
  // CalcAngularMomentum();
  // Copy from attitude class
  angular_momentum_spacecraft_b_Nms_ = previous_inertia_tensor_kgm2_ * angular_velocity_b_rad_s_;
  angular_momentum_total_b_Nms_ = angular_momentum_reaction_wheel_b_Nms_ + angular_momentum_spacecraft_b_Nms_;
  libra::Quaternion q_b2i = quaternion_i2b_.Conjugate();
  angular_momentum_total_i_Nms_ = q_b2i.FrameConversion(angular_momentum_total_b_Nms_);
  angular_momentum_total_Nms_ = angular_momentum_total_i_Nms_.CalcNorm();

  kinetic_energy_J_ = 0.5 * libra::InnerProduct(angular_momentum_spacecraft_b_Nms_, angular_velocity_b_rad_s_);
}

void AttitudeDetermination::Update(const SimulationTime& sim_time, const libra::Vector<3>& target_vector_lmn)
{
  target_vectors_lmn_.insert({ sim_time.GetElapsedTime_s(), target_vector_lmn });
  // NOTE: component coordinate and body coordinate is the common.
  angular_velocity_b_rad_s_ = gyro_sensor_->GetMeasuredAngularVelocity_c_rad_s();

  // Find sun direction from Sun sensors
  bool sun_detected = false;
  for (int i = 0; i < 6; i++) {
    if (sun_sensors_(i)->GetSunDetectedFlag()) {
      sun_detected = true;
      sun_dir_b_ = sun_sensors_(i)->GetMeasuredSunDirection_b();
      break;
    }
  }

  static libra::Quaternion q_i2b_0 = quaternion_i2b_;
  static libra::Vector<3> sun_dir_b_0 = sun_dir_b_;
  if (sun_detected) {
    q_i2b_0 = quaternion_i2b_;
    sun_dir_b_0 = sun_dir_b_;
    // FIXME: use EKF?
    quaternion_i2b_ = attitude_true_->GetQuaternion_i2b();  // update by the true q.
  }
  else {
    libra::Quaternion q_b_02b_i = q_i2b_0.Conjugate() * quaternion_i2b_;
    sun_dir_b_ = q_b_02b_i.FrameConversion(sun_dir_b_0);
    Propagate(sim_time.GetElapsedTime_s());
  }
  is_valid_ = true;
  if (sun_dir_b_.CalcNorm() == 0) {
    is_valid_ = false;
    return;
  }
  // Attitude propagation. TODO: initialize by EKF result?
  Propagate(sim_time.GetElapsedTime_s());

  // Geo Mag direction
  m_b_ = (magnetometer_->GetMeasuredMagneticField_c_nT()).CalcNormalizedVector();
  n_b_ = libra::OuterProduct(sun_dir_b_, m_b_);
  double n_b_norm = n_b_.CalcNorm();
  // if (n_b_norm < sin(5 * libra::deg_to_rad)) is_valid_ = false;

  n_b_ /= n_b_norm;
  l_b_ = (libra::OuterProduct(m_b_, n_b_)).CalcNormalizedVector();
  libra::Matrix<3, 3> DCM_lmn2b;
  for (int i = 0; i < 3; i++) {
    DCM_lmn2b(i, 0) = l_b_(i);
    DCM_lmn2b(i, 1) = m_b_(i);
    DCM_lmn2b(i, 2) = n_b_(i);
  }
  // TODO: should consider the value error;
  target_dir_b_ = DCM_lmn2b * target_vector_lmn;

  // For error quaternion
  double phi = acos(target_dir_b_(2));
  double sin_phi = sin(phi);

  // TODO: add attitude propagation here.

  // FIXME: the unintentional change of the inertia_tensor.
  // libra::Matrix<3, 3> dot_inertia_tensor =
  //  (1.0 / (sim_time.GetSimulationStep_s())) * (inertia_tensor_kgm2_ - previous_inertia_tensor_kgm2_);
  // torque_inertia_tensor_change_b_Nm_ = dot_inertia_tensor * angular_velocity_b_rad_s_;
  // inverse_inertia_tensor_ = CalcInverseMatrix(inertia_tensor_kgm2_);
}

libra::Matrix<4, 4> AttitudeDetermination::CalcAngularVelocityMatrix(libra::Vector<3> angular_velocity_b_rad_s) {
  libra::Matrix<4, 4> angular_velocity_matrix;

  angular_velocity_matrix[0][0] = 0.0f;
  angular_velocity_matrix[0][1] = angular_velocity_b_rad_s[2];
  angular_velocity_matrix[0][2] = -angular_velocity_b_rad_s[1];
  angular_velocity_matrix[0][3] = angular_velocity_b_rad_s[0];
  angular_velocity_matrix[1][0] = -angular_velocity_b_rad_s[2];
  angular_velocity_matrix[1][1] = 0.0f;
  angular_velocity_matrix[1][2] = angular_velocity_b_rad_s[0];
  angular_velocity_matrix[1][3] = angular_velocity_b_rad_s[1];
  angular_velocity_matrix[2][0] = angular_velocity_b_rad_s[1];
  angular_velocity_matrix[2][1] = -angular_velocity_b_rad_s[0];
  angular_velocity_matrix[2][2] = 0.0f;
  angular_velocity_matrix[2][3] = angular_velocity_b_rad_s[2];
  angular_velocity_matrix[3][0] = -angular_velocity_b_rad_s[0];
  angular_velocity_matrix[3][1] = -angular_velocity_b_rad_s[1];
  angular_velocity_matrix[3][2] = -angular_velocity_b_rad_s[2];
  angular_velocity_matrix[3][3] = 0.0f;

  return angular_velocity_matrix;
}

libra::Vector<7> AttitudeDetermination::AttitudeDynamicsAndKinematics(libra::Vector<7> x, double t) {
  UNUSED(t);

  libra::Vector<7> dxdt;

  libra::Vector<3> omega_b;
  for (int i = 0; i < 3; i++) {
    omega_b[i] = x[i];
  }
  libra::Vector<3> angular_momentum_total_b_Nms = (previous_inertia_tensor_kgm2_ * omega_b) + angular_momentum_reaction_wheel_b_Nms_;
  libra::Vector<3> rhs =
    inverse_inertia_tensor_ * (torque_b_Nm_ - libra::OuterProduct(omega_b, angular_momentum_total_b_Nms) - torque_inertia_tensor_change_b_Nm_);

  for (int i = 0; i < 3; ++i) {
    dxdt[i] = rhs[i];
  }

  libra::Vector<4> quaternion_i2b;
  for (int i = 0; i < 4; i++) {
    quaternion_i2b[i] = x[i + 3];
  }

  libra::Vector<4> d_quaternion = 0.5 * CalcAngularVelocityMatrix(omega_b) * quaternion_i2b;

  for (int i = 0; i < 4; i++) {
    dxdt[i + 3] = d_quaternion[i];
  }

  return dxdt;
}

void AttitudeDetermination::RungeKuttaOneStep(double t, double dt) {
  libra::Vector<7> x;
  for (int i = 0; i < 3; i++) {
    x[i] = angular_velocity_b_rad_s_[i];
  }
  for (int i = 0; i < 4; i++) {
    x[i + 3] = quaternion_i2b_[i];
  }

  libra::Vector<7> k1, k2, k3, k4;
  libra::Vector<7> xk2, xk3, xk4;

  k1 = AttitudeDynamicsAndKinematics(x, t);
  xk2 = x + (dt / 2.0) * k1;

  k2 = AttitudeDynamicsAndKinematics(xk2, (t + dt / 2.0));
  xk3 = x + (dt / 2.0) * k2;

  k3 = AttitudeDynamicsAndKinematics(xk3, (t + dt / 2.0));
  xk4 = x + dt * k3;

  k4 = AttitudeDynamicsAndKinematics(xk4, (t + dt));

  libra::Vector<7> next_x = x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);

  for (int i = 0; i < 3; i++) {
    angular_velocity_b_rad_s_[i] = next_x[i];
  }
  for (int i = 0; i < 4; i++) {
    quaternion_i2b_[i] = next_x[i + 3];
  }
  quaternion_i2b_.Normalize();
}