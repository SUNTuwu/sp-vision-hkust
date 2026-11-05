#include "tasks/auto_aim/aimer.hpp"
#include <cassert>
#include <cmath>
int main(int argc,char **argv) {
  assert(argc==2);
  auto run=[&](int seconds,Eigen::Vector3d muzzle) {
    auto t=std::chrono::steady_clock::time_point(std::chrono::seconds(seconds));
    auto_aim::Armor armor(0,1.f,cv::Rect(0,0,20,10),{{0,0},{20,0},{20,10},{0,10}});armor.name=auto_aim::ArmorName::three;armor.type=auto_aim::ArmorType::small;
    armor.priority=auto_aim::ArmorPriority::first;armor.xyz_in_world={4,1,.2};armor.ypr_in_world={0,0,0};
    auto_aim::Target target(armor,t,.2,4,Eigen::VectorXd::Ones(11));
    auto_aim::Aimer aimer(argv[1]);
    return aimer.aim({target},t,24.,true,t+std::chrono::milliseconds(10),muzzle);
  };
  auto zero=run(10,{0,0,0}),offset=run(10,{.08,-.05,.01}),shift=run(100000,{.08,-.05,.01});
  assert(zero.control&&offset.control&&shift.control);
  assert(std::abs(zero.yaw-std::atan2(1.,4.))<1e-9);
  assert(std::abs(offset.yaw-std::atan2(1.05,3.92))<1e-9);
  assert(std::abs(offset.yaw-shift.yaw)<1e-9&&std::abs(offset.pitch-shift.pitch)<1e-9);
  assert(std::isfinite(offset.pitch));
}
