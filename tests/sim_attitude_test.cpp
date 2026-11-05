#include "io/sim_attitude.hpp"
#include <cassert>
int main() {
  using Eigen::AngleAxisd;using Eigen::Vector3d;using Eigen::Quaterniond;
  io::AttitudeHistory history;
  auto q=[](double angle){return Quaterniond(AngleAxisd(angle,Vector3d::UnitZ()));};
  history.push(1000000000,q(170*M_PI/180));history.push(1002000000,q(-170*M_PI/180));
  auto middle=history.sample(1001000000);assert(middle);
  assert((middle->toRotationMatrix()*Vector3d::UnitX()+Vector3d::UnitX()).norm()<1e-10);
  assert(!history.sample(999000000));assert(!history.sample(1010000000));
  history.push(0,q(0));assert(history.sample(0));assert(!history.sample(1001000000));
  for(double roll:{-.35,0.,.35}) for(double pitch:{-.3,0.,.3}) for(double yaw:{-.6,.2}) {
    Eigen::Matrix3d mount=(AngleAxisd(.8,Vector3d::UnitZ())*AngleAxisd(pitch,Vector3d::UnitY())*AngleAxisd(roll,Vector3d::UnitX())).toRotationMatrix();
    Eigen::Vector3d world=mount*io::aim_direction(yaw,-.25);
    auto motors=io::motor_angles(mount,std::atan2(world.y(),world.x()),std::atan2(-world.z(),std::hypot(world.x(),world.y())));
    assert(std::abs(motors[0]-yaw)<1e-10);assert(std::abs(motors[1]+.25)<1e-10);
  }
}
