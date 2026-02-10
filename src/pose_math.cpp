#include "world_model/pose_math.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/Cholesky>   // <-- for LDLT
#include <cmath>
#include <stdexcept>

namespace wm
{

// ============================================================
// so(3) helpers
// ============================================================

static Eigen::Matrix3d skew(const Eigen::Vector3d& v)
{
  Eigen::Matrix3d S;
  S <<     0.0, -v.z(),  v.y(),
        v.z(),     0.0, -v.x(),
       -v.y(),  v.x(),     0.0;
  return S;
}

static Eigen::Vector3d vee(const Eigen::Matrix3d& S)
{
  return Eigen::Vector3d(S(2,1), S(0,2), S(1,0));
}

// ============================================================
// SE(3) logarithm map
// ============================================================

Eigen::Matrix<double,6,1>
se3_log(const Eigen::Isometry3d& T)
{
  Eigen::Matrix<double,6,1> xi;
  xi.setZero();

  const Eigen::Matrix3d& R = T.rotation();
  const Eigen::Vector3d& t = T.translation();

  double cos_theta = (R.trace() - 1.0) * 0.5;
  cos_theta = std::min(1.0, std::max(-1.0, cos_theta));
  double theta = std::acos(cos_theta);

  Eigen::Vector3d omega = Eigen::Vector3d::Zero();
  Eigen::Matrix3d Omega = Eigen::Matrix3d::Zero();

  if (theta < 1e-8)
  {
    Omega = 0.5 * (R - R.transpose());
    omega = vee(Omega);
  }
  else
  {
    Omega = (theta / (2.0 * std::sin(theta))) * (R - R.transpose());
    omega = vee(Omega);
  }

  Eigen::Matrix3d Omega_hat = skew(omega);
  Eigen::Matrix3d V_inv = Eigen::Matrix3d::Identity();

  if (theta < 1e-8)
  {
    V_inv -= 0.5 * Omega_hat;
  }
  else
  {
    double half_theta = 0.5 * theta;
    double cot_half_theta = 1.0 / std::tan(half_theta);

    V_inv -= 0.5 * Omega_hat;
    V_inv += (1.0 - theta * cot_half_theta) /
             (theta * theta) * (Omega_hat * Omega_hat);
  }

  xi.head<3>() = V_inv * t;
  xi.tail<3>() = omega;

  return xi;
}

// ============================================================
// SE(3) exponential map
// ============================================================

Eigen::Isometry3d
se3_exp(const Eigen::Matrix<double,6,1>& xi)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();

  Eigen::Vector3d rho   = xi.head<3>();
  Eigen::Vector3d omega = xi.tail<3>();

  double theta = omega.norm();
  Eigen::Matrix3d Omega_hat = skew(omega);

  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d V = Eigen::Matrix3d::Identity();

  if (theta < 1e-8)
  {
    R += Omega_hat;
    V += 0.5 * Omega_hat;
  }
  else
  {
    Eigen::Matrix3d Omega_hat2 = Omega_hat * Omega_hat;

    R += (std::sin(theta) / theta) * Omega_hat;
    R += ((1.0 - std::cos(theta)) / (theta * theta)) * Omega_hat2;

    V += ((1.0 - std::cos(theta)) / (theta * theta)) * Omega_hat;
    V += ((theta - std::sin(theta)) /
          (theta * theta * theta)) * Omega_hat2;
  }

  T.linear() = R;
  T.translation() = V * rho;
  return T;
}

// ============================================================
// Mahalanobis distance (ROBUST VERSION)
// ============================================================

double mahalanobis_distance(
  const PoseBelief& a,
  const PoseBelief& b)
{
  Eigen::Isometry3d T_err =
    a.mean.inverse() * b.mean;

  Eigen::Matrix<double,6,1> delta = se3_log(T_err);

  Eigen::Matrix<double,6,6> S =
    a.cov + b.cov;

  // Use LDLT instead of direct inversion
  Eigen::LDLT<Eigen::Matrix<double,6,6>> ldlt(S);
  if (ldlt.info() != Eigen::Success)
  {
    throw std::runtime_error(
      "Mahalanobis distance: covariance not invertible");
  }

  double d2 = delta.transpose() * ldlt.solve(delta);
  return std::sqrt(d2);
}

} // namespace wm
