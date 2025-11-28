#include <iostream>
#include <so3_control/SO3Control.h>

#include <ros/ros.h>

SO3Control::SO3Control()
  : mass_(0.5)
  , g_(9.81)
{
  acc_.setZero();
}

void
SO3Control::setMass(const double mass)
{
  mass_ = mass;
}

void
SO3Control::setGravity(const double g)
{
  g_ = g;
}

void
SO3Control::setPosition(const Eigen::Vector3d& position)
{
  pos_ = position;
}

void
SO3Control::setVelocity(const Eigen::Vector3d& velocity)
{
  vel_ = velocity;
}



/**
 * @brief 计算SO3控制器的控制输出，其中包括推力和姿态
 * 该函数根据输入的期望位置、速度、加速度和偏航角度，计算出所需的推力和姿态控制输出。
 * 
 * @param des_pos 世界坐标系下的期望位置 [x, y, z] 
 * @param des_vel 世界坐标系下的期望速度 [vx, vy, vz] 
 * @param des_acc 世界坐标系下的期望加速度 [ax, ay, az] 
 * @param des_yaw 期望偏航角度（弧度）
 * @param des_yaw_dot 期望偏航角速度（未使用）
 * @param kx 位置反馈增益 [kx_x, kx_y, kx_z] 
 * @param kv 速度反馈增益 [kv_x, kv_y, kv_z] 
 */
void
SO3Control::calculateControl(const Eigen::Vector3d& des_pos,
                             const Eigen::Vector3d& des_vel,
                             const Eigen::Vector3d& des_acc,
                             const double des_yaw, const double des_yaw_dot,
                             const Eigen::Vector3d& kx,
                             const Eigen::Vector3d& kv)
{
  //  ROS_INFO("Error %lf %lf %lf", (des_pos - pos_).norm(),
  //           (des_vel - vel_).norm(), (des_acc - acc_).norm());

  bool flag_use_pos = !(std::isnan(des_pos(0)) || std::isnan(des_pos(1)) || std::isnan(des_pos(2)));
  bool flag_use_vel = !(std::isnan(des_vel(0)) || std::isnan(des_vel(1)) || std::isnan(des_vel(2)));
  bool flag_use_acc = !(std::isnan(des_acc(0)) || std::isnan(des_acc(1)) || std::isnan(des_acc(2)));

  Eigen::Vector3d totalError(Eigen::Vector3d::Zero());
  if ( flag_use_pos ) totalError.noalias() += des_pos - pos_;
  if ( flag_use_vel ) totalError.noalias() += des_vel - vel_;
  if ( flag_use_acc ) totalError.noalias() += des_acc - acc_;    

  // 加速度增益的设置
  Eigen::Vector3d ka(fabs(totalError[0]) > 3 ? 0 : (fabs(totalError[0]) * 0.0),
                     fabs(totalError[1]) > 3 ? 0 : (fabs(totalError[1]) * 0.0),
                     fabs(totalError[2]) > 3 ? 0 : (fabs(totalError[2]) * 0.0));

  // std::cout << des_pos.transpose() << std::endl;
  // std::cout << des_vel.transpose() << std::endl;
  // std::cout << des_acc.transpose() << std::endl;
  // std::cout << des_yaw << std::endl;
  // std::cout << pos_.transpose() << std::endl;
  // std::cout << vel_.transpose() << std::endl;
  // std::cout << acc_.transpose() << std::endl;
  

  force_ = mass_ * g_ * Eigen::Vector3d(0, 0, 1);  // 基础重力补偿
  // 三轴的反馈控制力计算
  // force_[0] = kx_x * Δx + kv_x * Δvx
  // force_[1] = kx_y * Δy + kv_y * Δvy
  // force_[2] = kx_z * Δz + kv_z * Δvz
  if ( flag_use_pos ) force_.noalias() += kx.asDiagonal() * (des_pos - pos_);  // position feedback
  if ( flag_use_vel ) force_.noalias() += kv.asDiagonal() * (des_vel - vel_);  // velocity feedback
  if ( flag_use_acc ) force_.noalias() += mass_ * ka.asDiagonal() * (des_acc - acc_) + mass_ * (des_acc); // 没用到acceleration feedforward

  // Limit control angle to 45 degree
  double          theta = M_PI / 4;
  double          c     = cos(theta);
  Eigen::Vector3d f;
  f.noalias() = force_ - mass_ * g_ * Eigen::Vector3d(0, 0, 1);   // f = 总控制力 - 重力项（mass_*g_*z轴）→ 即扣除重力后的有效控制力
  
  // 针对45度的约束，重新计算控制力的缩放因子
  // 对f进行缩放，使得最终的控制力force_与Z轴的夹角不超过45度
  if (Eigen::Vector3d(0, 0, 1).dot(force_ / force_.norm()) < c)   // Zb * f/|f|(点乘就是投影)， 即控制力与Z轴夹角yaw是否小于45度
  {
    //  A*s² + B*s + C = 0
    // [(s * f + mass_ * g_ * [0,0,1]) · [0,0,1]] / ||s * f + mass_ * g_ * [0,0,1]|| ≥ cos(θ) 如下约束条件转换为二次方程后的结果
    double nf        = f.norm();  // 推力的大小
    double A         = c * c * nf * nf - f(2) * f(2);
    double B         = 2 * (c * c - 1) * f(2) * mass_ * g_;
    double C         = (c * c - 1) * mass_ * mass_ * g_ * g_;
    double s         = (-B + sqrt(B * B - 4 * A * C)) / (2 * A);
    force_.noalias() = s * f + mass_ * g_ * Eigen::Vector3d(0, 0, 1); 
  }
  Eigen::Vector3d b1c, b2c, b3c;
  Eigen::Vector3d b1d(cos(des_yaw), sin(des_yaw), 0);  // Xc = [cos yaw, sin yaw, 0]

  if (force_.norm() > 1e-6)     //  Zb = f/|f|
    b3c.noalias() = force_.normalized(); 
  else
    b3c.noalias() = Eigen::Vector3d(0, 0, 1);   // 数值过小就直接取本体的Z轴

  b2c.noalias() = b3c.cross(b1d).normalized();  //  Yb = Zb x Xc / |Zb x Xc|
  b1c.noalias() = b2c.cross(b3c).normalized();  //  Xb = Yb x Zb

  Eigen::Matrix3d R; //  创建一个3x3的旋转矩阵R，用于从机体坐标系(world)到世界坐标系(body)的转换
  R << b1c, b2c, b3c; //  Rotation matrix from body to world 

  orientation_ = Eigen::Quaterniond(R);   //  旋转矩阵转四元数
}

const Eigen::Vector3d&
SO3Control::getComputedForce(void)
{
  return force_;
}

const Eigen::Quaterniond&
SO3Control::getComputedOrientation(void)
{
  return orientation_;
}

void
SO3Control::setAcc(const Eigen::Vector3d& acc)
{
  acc_ = acc;
}
