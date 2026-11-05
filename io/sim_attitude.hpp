#pragma once
#include <Eigen/Geometry>
#include <deque>
#include <optional>
#include <cstdint>
#include <cmath>

namespace io {
// Callers serialize push/sample. No extrapolation across a stale IMU gap.
class AttitudeHistory {
 public:
  void push(int64_t ns, Eigen::Quaterniond q) {
    if(!q.coeffs().allFinite() || q.norm()<1e-9) return;
    if(!samples.empty() && ns<samples.back().first) samples.clear();
    if(!samples.empty() && ns==samples.back().first) return;
    samples.emplace_back(ns,q.normalized());
    while(samples.size()>1500) samples.pop_front();
  }
  std::optional<Eigen::Quaterniond> sample(int64_t ns) const {
    for(size_t i=0;i<samples.size();++i) {
      if(samples[i].first==ns) return samples[i].second;
      if(samples[i].first>ns) {
        if(i==0) return std::nullopt;
        auto & a=samples[i-1];auto & b=samples[i];
        if(b.first-a.first>20000000) return std::nullopt;
        return a.second.slerp(double(ns-a.first)/double(b.first-a.first),b.second).normalized();
      }
    }
    if(!samples.empty() && ns-samples.back().first<=4000000) return samples.back().second;
    return std::nullopt;
  }
 private:
  std::deque<std::pair<int64_t,Eigen::Quaterniond>> samples;
};
inline Eigen::Vector3d aim_direction(double yaw,double pitch) {
  return {std::cos(pitch)*std::cos(yaw),std::cos(pitch)*std::sin(yaw),-std::sin(pitch)};
}
inline Eigen::Vector2d motor_angles(const Eigen::Matrix3d & world_from_mount,double yaw,double pitch) {
  const Eigen::Vector3d v=world_from_mount.transpose()*aim_direction(yaw,pitch);
  return {std::atan2(v.y(),v.x()),std::atan2(-v.z(),std::hypot(v.x(),v.y()))};
}
}
