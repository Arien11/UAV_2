#include "quadrotor_simulator/Quadrotor.h"
#include "ode/boost/numeric/odeint.hpp"
#include <Eigen/Geometry>
#include <boost/bind.hpp>
#include <iostream>

#include <ros/ros.h>
namespace odeint = boost::numeric::odeint;

namespace QuadrotorSimulator
{

Quadrotor::Quadrotor(void)
{
  alpha0     = 48; // degree
  g_         = 9.81;
  mass_      = 0.98; // 0.5;
  double Ixx = 2.64e-3, Iyy = 2.64e-3, Izz = 4.96e-3;
  prop_radius_ = 0.062;
  J_           = Eigen::Vector3d(Ixx, Iyy, Izz).asDiagonal();

  kf_ = 8.98132e-9;
  // km_ = 2.5e-9; // from Nate
  // km = (Cq/Ct)*Dia*kf
  // Cq/Ct for 8 inch props from UIUC prop db ~ 0.07
  km_ = 0.07 * (3 * prop_radius_) * kf_;

  arm_length_          = 0.26;
  motor_time_constant_ = 1.0 / 30;
  min_rpm_             = 1200;
  max_rpm_             = 35000;

  state_.x = Eigen::Vector3d::Zero();
  // state_.x << 40.0, -60.0, 10.0;
  state_.v         = Eigen::Vector3d::Zero();
  state_.R         = Eigen::Matrix3d::Identity();
  state_.omega     = Eigen::Vector3d::Zero();
  state_.motor_rpm = Eigen::Array4d::Zero();

  external_force_.setZero();

  updateInternalState();

  input_ = Eigen::Array4d::Zero();
}

void
Quadrotor::step(double dt)    // 四旋翼飞行器状态更新函数
{
  auto save = internal_state_;
  // 调用了ode数值积分器进行动力学模型更新
  // boost::ref(*this)传递Quadrotor对象本身（实现了operator()函数）
  odeint::integrate(boost::ref(*this), internal_state_, 0.0, dt, dt);   

  // 检查内部状态是否为无效值
  for (int i = 0; i < 22; ++i)
  {
    if (std::isnan(internal_state_[i]))
    {
      std::cout << "dump " << i << " << pos ";
      for (int j = 0; j < 22; ++j)
      {
        std::cout << save[j] << " ";
      }
      std::cout << std::endl;
      internal_state_ = save;
      break;
    }
  }

  // 更新状态变量
  for (int i = 0; i < 3; i++)
  {
    state_.x(i) = internal_state_[0 + i];
    state_.v(i) = internal_state_[3 + i];
    state_.R(i, 0) = internal_state_[6 + i];
    state_.R(i, 1) = internal_state_[9 + i];
    state_.R(i, 2) = internal_state_[12 + i];
    state_.omega(i) = internal_state_[15 + i];
  }
  // 从内部状态数组中提取四旋翼飞行器的电机转速
  state_.motor_rpm(0) = internal_state_[18];
  state_.motor_rpm(1) = internal_state_[19];
  state_.motor_rpm(2) = internal_state_[20];
  state_.motor_rpm(3) = internal_state_[21];

  // Re-orthonormalize R (polar decomposition)
  // 确保四旋翼飞行器的姿态矩阵正交化
  Eigen::LLT<Eigen::Matrix3d> llt(state_.R.transpose() * state_.R);
  Eigen::Matrix3d             P = llt.matrixL();
  Eigen::Matrix3d             R = state_.R * P.inverse();
  state_.R                      = R;

  // 地面碰撞检测
  if (state_.x(2) < 0.0 && state_.v(2) < 0)
  {
    state_.x(2) = 0;
    state_.v(2) = 0;
  }
  updateInternalState();
}

/**
 * @brief 四旋翼飞行器动力学模型
 * 该函数根据当前系统状态和输入，计算四旋翼飞行器的状态导数（微分方程结果）。
 * @param x 当前系统状态向量（22维数组）
 * @param dxdt 输出的状态导数向量（微分方程结果）
 * @param t 时间参数（未使用）
 */
void
Quadrotor::operator()(const Quadrotor::InternalState& x,
                      Quadrotor::InternalState& dxdt, const double /* t */)
{
  // =============== 状态变量解析 =============== //
  State cur_state;
  for (int i = 0; i < 3; i++)
  {
    cur_state.x(i) = x[0 + i];      // 位置：x, y, z
    cur_state.v(i) = x[3 + i];      // 速度：vx, vy, vz
    cur_state.R(i, 0) = x[6 + i];   // 姿态矩阵R的第一列
    cur_state.R(i, 1) = x[9 + i];   // 姿态矩阵R的第二列
    cur_state.R(i, 2) = x[12 + i];  // 姿态矩阵R的第三列
    cur_state.omega(i) = x[15 + i]; // 角速度：ωx, ωy, ωz
  }
  for (int i = 0; i < 4; i++)
  {
    cur_state.motor_rpm(i) = x[18 + i]; // 四个电机的转速
  }

  // ---- 姿态矩阵正交化 ---- //
  // 通过极分解确保旋转矩阵的正交性
  // 防止数值积分过程中姿态矩阵失去正交性
  Eigen::LLT<Eigen::Matrix3d> llt(cur_state.R.transpose() * cur_state.R);
  Eigen::Matrix3d             P = llt.matrixL();                  // Cholesky分解的下三角矩阵
  Eigen::Matrix3d             R = cur_state.R * P.inverse();      // 正交化后的姿态矩阵

  // ---- 定义状态导数变量 ---- //
  Eigen::Vector3d x_dot, v_dot, omega_dot;                        // 位置、速度、角速度导数
  Eigen::Matrix3d R_dot;                                          // 姿态矩阵导数
  Eigen::Array4d  motor_rpm_dot;                                  // 电机转速导数
  Eigen::Vector3d vnorm;                                          // 速度方向单位向量
  Eigen::Array4d  motor_rpm_sq;                                   // 电机转速平方
  Eigen::Matrix3d omega_vee(Eigen::Matrix3d::Zero());             // 角速度的反对称矩阵

  // ---- 构建角速度的反对称矩阵 ω^ ---- //
  // (用于旋转矩阵导数计算) R_dot = R * ω^
  /*
    [0    -ωz   ωy
     ωz    0   -ωx
     -ωy   ωx    0]
  */
  omega_vee(2, 1) = cur_state.omega(0);                           // ωx
  omega_vee(1, 2) = -cur_state.omega(0);                          // -ωx
  omega_vee(0, 2) = cur_state.omega(1);                           // ωy
  omega_vee(2, 0) = -cur_state.omega(1);                          // -ωy
  omega_vee(1, 0) = cur_state.omega(2);                           // ωz
  omega_vee(0, 1) = -cur_state.omega(2);                          // -ωz

  /*
  u = [kf    kf    kf    kf    [W1^2  = [u1
       0     kf*L  0     -kf*L  W2^2     u2
       -kf*L 0     kf*L  0      W3^2     u3
       km    -km   km    -km]   W4^2]    u4]
   */
   // 计算电机转速平方（推力与转速平方成正比）
  motor_rpm_sq = cur_state.motor_rpm.array().square();

  // ---- 计算总推力 ---- //
  //F = kf × (ω₁² + ω₂² + ω₃² + ω₄²) = kf × Σω_i² = u1
  double thrust = kf_ * motor_rpm_sq.sum();

  // ---- 计算三轴力矩 ---- //
  Eigen::Vector3d moments;
  moments(0) = kf_ * (motor_rpm_sq(2) - motor_rpm_sq(3)) * arm_length_; // 滚转力矩 τ_x = u2
  moments(1) = kf_ * (motor_rpm_sq(1) - motor_rpm_sq(0)) * arm_length_; // 俯仰力矩 τ_y = u3  
  moments(2) = km_ * (motor_rpm_sq(0) + motor_rpm_sq(1) - motor_rpm_sq(2) -
                      motor_rpm_sq(3));                                 // 偏航力矩 τ_z = u4

  // ---- 计算空气阻力 ---- //
  // 计算空气阻力：F_drag = 0.5 × ρ × C_d × A × v²
  // 简化模型：阻力 = 阻力系数 × 参考面积 × 速度平方
  double resistance = 0.1 *                                             // 阻力系数 C_d
                      3.14159265 * (arm_length_) * (arm_length_) *      // 参考面积 S = π × r²
                      cur_state.v.norm() * cur_state.v.norm();          // 速度平方 v²

  // ---- 计算阻力方向单位向量 ---- //
  // 用于空气阻力与速度方向相反
  vnorm = cur_state.v;
  if (vnorm.norm() != 0)
  {
    vnorm.normalize(); // 归一化为单位向量
  }
  
  // =============== 状态导数计算 =============== //
  // ---- 计算位置导数 ---- //
  // ẋ = v 
  x_dot = cur_state.v;
  
  // ---- 计算速度导数 ---- //
  // m·a = ΣF
  // a = (-重力) + (推力) + (外部力) - (空气阻力)
  v_dot = -Eigen::Vector3d(0, 0, g_) +        // 重力加速度向下
          thrust * R.col(2) / mass_ +         // 推力沿机体Z轴方向(Zb)
          external_force_ / mass_ -           // 外部作用力
          resistance * vnorm / mass_;         // 空气阻力与速度方向相反

  // ---- 记录当前加速度（用于外部访问） ---- //
  // a = (-重力) + (推力) + (外部力) - (空气阻力)
  acc_ = v_dot;

  // ---- 计算姿态矩阵导数 ---- //
  // Ṙ = R × ω^ (角速度对姿态矩阵的导数)
  R_dot = R * omega_vee;
  
  // ---- 计算角速度导数 ---- //
  // J·ώ + ω × (J·ω) = τ
  // ώ = J⁻¹ × [τ - ω × (J·ω)] 
  omega_dot =
    J_.inverse() *
    (moments - cur_state.omega.cross(J_ * cur_state.omega) + external_moment_);
  
  // ---- 计算电机转速导数 ---- //
  // 一阶惯性环节：τω̇ + ω = ω_desired
  // 模拟电机响应延迟，τ为电机时间常数
  motor_rpm_dot = (input_ - cur_state.motor_rpm) / motor_time_constant_;

  // 将导数结果组装回22维状态导数数组
  for (int i = 0; i < 3; i++)
  {
    dxdt[0 + i]  = x_dot(i);       // 位置导数
    dxdt[3 + i]  = v_dot(i);       // 速度导数
    dxdt[6 + i]  = R_dot(i, 0);    // 姿态矩阵第一列导数
    dxdt[9 + i]  = R_dot(i, 1);    // 姿态矩阵第二列导数
    dxdt[12 + i] = R_dot(i, 2);    // 姿态矩阵第三列导数
    dxdt[15 + i] = omega_dot(i);   // 角速度导数12  
  }
  for (int i = 0; i < 4; i++)
  {
    dxdt[18 + i] = motor_rpm_dot(i); // 电机转速导数
  }
  
  // ---- 数值稳定性处理 ---- //
  // 检查并修复NaN值，确保数值积分稳定性
  for (int i = 0; i < 22; ++i)
  {
    if (std::isnan(dxdt[i]))
    {
      dxdt[i] = 0; // 将NaN值设为0，确保数值积分稳定性
    }
  }
}

void
Quadrotor::setInput(double u1, double u2, double u3, double u4)
{
  input_(0) = u1;
  input_(1) = u2;
  input_(2) = u3;
  input_(3) = u4;
  for (int i = 0; i < 4; i++)
  {
    if (std::isnan(input_(i)))
    {
      input_(i) = (max_rpm_ + min_rpm_) / 2;
      std::cout << "NAN input ";
    }
    if (input_(i) > max_rpm_)
      input_(i) = max_rpm_;
    else if (input_(i) < min_rpm_)
      input_(i) = min_rpm_;
  }
}

const Quadrotor::State&
Quadrotor::getState(void) const
{
  return state_;
}
void
Quadrotor::setState(const Quadrotor::State& state)
{
  state_.x         = state.x;
  state_.v         = state.v;
  state_.R         = state.R;
  state_.omega     = state.omega;
  state_.motor_rpm = state.motor_rpm;

  updateInternalState();
}

void
Quadrotor::setStatePos(const Eigen::Vector3d& Pos)
{
  state_.x = Pos;

  updateInternalState();
}

double
Quadrotor::getMass(void) const
{
  return mass_;
}
void
Quadrotor::setMass(double mass)
{
  mass_ = mass;
}

double
Quadrotor::getGravity(void) const
{
  return g_;
}
void
Quadrotor::setGravity(double g)
{
  g_ = g;
}

const Eigen::Matrix3d&
Quadrotor::getInertia(void) const
{
  return J_;
}
void
Quadrotor::setInertia(const Eigen::Matrix3d& inertia)
{
  if (inertia != inertia.transpose())
  {
    std::cerr << "Inertia matrix not symmetric, not setting" << std::endl;
    return;
  }
  J_ = inertia;
}

double
Quadrotor::getArmLength(void) const
{
  return arm_length_;
}
void
Quadrotor::setArmLength(double d)
{
  if (d <= 0)
  {
    std::cerr << "Arm length <= 0, not setting" << std::endl;
    return;
  }

  arm_length_ = d;
}

double
Quadrotor::getPropRadius(void) const
{
  return prop_radius_;
}
void
Quadrotor::setPropRadius(double r)
{
  if (r <= 0)
  {
    std::cerr << "Prop radius <= 0, not setting" << std::endl;
    return;
  }
  prop_radius_ = r;
}

double
Quadrotor::getPropellerThrustCoefficient(void) const
{
  return kf_;
}
void
Quadrotor::setPropellerThrustCoefficient(double kf)
{
  if (kf <= 0)
  {
    std::cerr << "Thrust coefficient <= 0, not setting" << std::endl;
    return;
  }

  kf_ = kf;
}

double
Quadrotor::getPropellerMomentCoefficient(void) const
{
  return km_;
}
void
Quadrotor::setPropellerMomentCoefficient(double km)
{
  if (km <= 0)
  {
    std::cerr << "Moment coefficient <= 0, not setting" << std::endl;
    return;
  }

  km_ = km;
}

double
Quadrotor::getMotorTimeConstant(void) const
{
  return motor_time_constant_;
}
void
Quadrotor::setMotorTimeConstant(double k)
{
  if (k <= 0)
  {
    std::cerr << "Motor time constant <= 0, not setting" << std::endl;
    return;
  }

  motor_time_constant_ = k;
}

const Eigen::Vector3d&
Quadrotor::getExternalForce(void) const
{
  return external_force_;
}
void
Quadrotor::setExternalForce(const Eigen::Vector3d& force)
{
  external_force_ = force;
}

const Eigen::Vector3d&
Quadrotor::getExternalMoment(void) const
{
  return external_moment_;
}
void
Quadrotor::setExternalMoment(const Eigen::Vector3d& moment)
{
  external_moment_ = moment;
}

double
Quadrotor::getMaxRPM(void) const
{
  return max_rpm_;
}
void
Quadrotor::setMaxRPM(double max_rpm)
{
  if (max_rpm <= 0)
  {
    std::cerr << "Max rpm <= 0, not setting" << std::endl;
    return;
  }
  max_rpm_ = max_rpm;
}

double
Quadrotor::getMinRPM(void) const
{
  return min_rpm_;
}
void
Quadrotor::setMinRPM(double min_rpm)
{
  if (min_rpm < 0)
  {
    std::cerr << "Min rpm < 0, not setting" << std::endl;
    return;
  }
  min_rpm_ = min_rpm;
}

void
Quadrotor::updateInternalState(void)
{
  for (int i = 0; i < 3; i++)
  {
    internal_state_[0 + i]  = state_.x(i);
    internal_state_[3 + i]  = state_.v(i);
    internal_state_[6 + i]  = state_.R(i, 0);
    internal_state_[9 + i]  = state_.R(i, 1);
    internal_state_[12 + i] = state_.R(i, 2);
    internal_state_[15 + i] = state_.omega(i);
  }
  internal_state_[18] = state_.motor_rpm(0);
  internal_state_[19] = state_.motor_rpm(1);
  internal_state_[20] = state_.motor_rpm(2);
  internal_state_[21] = state_.motor_rpm(3);
}

Eigen::Vector3d
Quadrotor::getAcc() const
{
  return acc_;
}
}