#pragma once

#include <cmath>
#include <deque>
#include <memory>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "modules/localization/odom/fast_lio2/include/so3_math.h"
#include "modules/localization/odom/fast_lio2/ros_compat.h"

constexpr double kPi = 3.14159265358979323846;
constexpr double G_m_s2 = 9.81;
constexpr int NUM_MATCH_POINTS = 5;

#define VEC_FROM_ARRAY(v) v[0], v[1], v[2]
#define MAT_FROM_ARRAY(v) v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]

using Pose6D = lidar_imu_init::Pose6D;
using PointType = pcl::PointXYZINormal;
using PointCloudXYZI = pcl::PointCloud<PointType>;
using PointVector = std::vector<PointType, Eigen::aligned_allocator<PointType>>;
using V3D = Eigen::Vector3d;
using M3D = Eigen::Matrix3d;
using V3F = Eigen::Vector3f;

struct MeasureGroup {
  MeasureGroup() : lidar(new PointCloudXYZI()) {}
  double lidar_beg_time = 0.0;
  double lidar_end_time = 0.0;
  PointCloudXYZI::Ptr lidar;
  std::deque<sensor_msgs::Imu::ConstPtr> imu;
};

template <typename T>
inline Pose6D set_pose6d(const double t, const Eigen::Matrix<T, 3, 1>& a,
                         const Eigen::Matrix<T, 3, 1>& g,
                         const Eigen::Matrix<T, 3, 1>& v,
                         const Eigen::Matrix<T, 3, 1>& p,
                         const Eigen::Matrix<T, 3, 3>& R) {
  Pose6D rot_kp;
  rot_kp.offset_time = t;
  for (int i = 0; i < 3; ++i) {
    rot_kp.acc[i] = a(i);
    rot_kp.gyr[i] = g(i);
    rot_kp.vel[i] = v(i);
    rot_kp.pos[i] = p(i);
    for (int j = 0; j < 3; ++j) rot_kp.rot[i * 3 + j] = R(i, j);
  }
  return rot_kp;
}

template <typename T>
inline bool esti_plane(Eigen::Matrix<T, 4, 1>& pca_result,
                       const PointVector& point, const T& threshold) {
  if (static_cast<int>(point.size()) < NUM_MATCH_POINTS) return false;
  Eigen::Matrix<T, NUM_MATCH_POINTS, 3> A;
  Eigen::Matrix<T, NUM_MATCH_POINTS, 1> b;
  b.setConstant(static_cast<T>(-1.0));
  for (int j = 0; j < NUM_MATCH_POINTS; ++j) {
    A(j, 0) = point[j].x;
    A(j, 1) = point[j].y;
    A(j, 2) = point[j].z;
  }
  const Eigen::Matrix<T, 3, 1> normvec = A.colPivHouseholderQr().solve(b);
  const T n = normvec.norm();
  if (!std::isfinite(n) || n <= static_cast<T>(1e-9)) return false;
  pca_result(0) = normvec(0) / n;
  pca_result(1) = normvec(1) / n;
  pca_result(2) = normvec(2) / n;
  pca_result(3) = static_cast<T>(1.0) / n;
  for (int j = 0; j < NUM_MATCH_POINTS; ++j) {
    if (std::fabs(pca_result(0) * point[j].x + pca_result(1) * point[j].y +
                  pca_result(2) * point[j].z + pca_result(3)) > threshold) {
      return false;
    }
  }
  return true;
}

inline bool SelectPlaneCorrespondence(const PointType& world, const V3D& body,
                                      const Eigen::Vector4f& plane,
                                      float* distance) {
  *distance = plane.x() * world.x + plane.y() * world.y + plane.z() * world.z +
              plane.w();
  const float body_norm = static_cast<float>(body.norm());
  if (body_norm <= 1e-6F) return false;
  const float score = 1.0F - 0.9F * std::fabs(*distance) / std::sqrt(body_norm);
  return score > 0.9F;
}
