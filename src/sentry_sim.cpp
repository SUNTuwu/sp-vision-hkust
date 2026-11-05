// ROS-only frontend: the hardware camera and serial entrypoints remain unchanged.
#include <rclcpp/rclcpp.hpp>
#include <shm_msgs/msg/image2m.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <auto_aim_interfaces/msg/sentry_gimbal_command.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <yaml-cpp/yaml.h>
#include <limits>
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tools/math_tools.hpp"

using Command = auto_aim_interfaces::msg::SentryGimbalCommand;
using TimePoint = std::chrono::steady_clock::time_point;
static TimePoint algorithm_time(int64_t ns) { return TimePoint(std::chrono::nanoseconds(ns)); }
static Eigen::Matrix3d rotation(const geometry_msgs::msg::Transform & t) {
  auto q=t.rotation; return Eigen::Quaterniond(q.w,q.x,q.y,q.z).normalized().toRotationMatrix();
}
static Eigen::Vector3d position(const geometry_msgs::msg::Transform & t) {
  return {t.translation.x,t.translation.y,t.translation.z};
}
class SimVision : public rclcpp::Node {
 public:
  SimVision() : Node("test_rv_sim"), buffer_(get_clock()), listener_(buffer_) {
    if (!get_parameter("use_sim_time").as_bool()) throw std::runtime_error("Simulation frontend requires use_sim_time=true");
    config_=declare_parameter<std::string>("config", "configs/sentry_sim.yaml");
    speed_=declare_parameter<double>("bullet_speed",24.0);
    detector_=std::make_unique<auto_aim::Detector>(config_,false);
    solver_=std::make_unique<auto_aim::Solver>(config_);
    reset_tracker();
    pub_=create_publisher<Command>("/serial_driver/sentry_gimbal_command",10);
    drawer_=create_publisher<sensor_msgs::msg::CompressedImage>("/armor_detector/armor_final/compressed",rclcpp::SensorDataQoS().keep_last(1));
    sub_=create_subscription<shm_msgs::msg::Image2m>("/camera/image_raw",rclcpp::SensorDataQoS().keep_last(1),[this](shm_msgs::msg::Image2m::ConstSharedPtr msg){receive(msg);});
    watchdog_=create_wall_timer(std::chrono::milliseconds(100),[this]{
      if (active_ && std::chrono::steady_clock::now()-last_arrival_>std::chrono::milliseconds(500)) { idle(); active_=false; }
    });
  }
 private:
  void reset_tracker() {
    tracker_=std::make_unique<auto_aim::Tracker>(config_,*solver_);
    aimer_=std::make_unique<auto_aim::Aimer>(config_);
    shooter_=std::make_unique<auto_aim::Shooter>(config_);
  }
  void idle() {
    Command c; c.header.stamp=now(); c.forced_main_yaw_target=std::numeric_limits<float>::quiet_NaN();pub_->publish(c);
  }
  void receive(shm_msgs::msg::Image2m::ConstSharedPtr msg) {
    const auto stamp=rclcpp::Time(msg->header.stamp); const auto ns=stamp.nanoseconds();
    if (last_stamp_>=0 && ns<last_stamp_) { reset_tracker(); last_draw_=0; }
    if (ns==last_stamp_) return;
    last_stamp_=ns; last_arrival_=std::chrono::steady_clock::now();active_=true;
    try {
      const std::string encoding(msg->encoding.data.begin(),msg->encoding.data.begin()+std::min<size_t>(msg->encoding.size,msg->encoding.data.size()));
      if(encoding!="bayer_rggb8" || !msg->width || !msg->height || msg->step<msg->width || uint64_t(msg->step)*msg->height>msg->data.size()) throw std::runtime_error("Invalid Bayer image");
      // All geometry comes from the canonical tunnel URDF at exposure time.
      auto camera=buffer_.lookupTransform("main_gimbal_link","camera_optical_frame",stamp,rclcpp::Duration::from_seconds(.06)).transform;
      auto barrel=buffer_.lookupTransform("main_gimbal_link","barrel_link",stamp,rclcpp::Duration::from_seconds(.06)).transform;
      solver_->set_camera_extrinsics(rotation(camera),position(camera));
      cv::Mat raw(msg->height,msg->width,CV_8UC1,const_cast<uint8_t*>(msg->data.data()),msg->step),image;
      cv::cvtColor(raw,image,cv::COLOR_BayerRGGB2BGR);
      auto armors=detector_->detect(image);
      for(auto & a:armors) a.priority=auto_aim::ArmorPriority::first;
      auto targets=tracker_->track(armors,algorithm_time(ns));
      io::Command cmd{false,false,0,0};
      if(!targets.empty()) cmd=aimer_->aim(targets,algorithm_time(ns),speed_,true,algorithm_time(now().nanoseconds()),position(barrel));
      auto angles=tools::eulers(rotation(barrel),2,1,0);
      cmd.shoot=shooter_->shoot(cmd,*aimer_,targets,angles);
      Command out;out.header.stamp=now();out.header.frame_id="main_gimbal_link";
      out.forced_main_yaw_target=std::numeric_limits<float>::quiet_NaN();
      out.target_yaw=cmd.yaw;out.target_pitch=cmd.pitch;out.main_target_yaw=0;
      const bool reachable=std::isfinite(cmd.yaw)&&std::isfinite(cmd.pitch)&&std::abs(cmd.yaw)<=M_PI/4&&std::abs(cmd.pitch)<=M_PI/3;
      // A yaw-only gate is insufficient when the pitch actuator is still moving.
      const bool aligned=std::abs(tools::limit_rad(cmd.yaw-angles[0]))<.015&&std::abs(cmd.pitch-angles[1])<.015;
      out.shoot_mode=cmd.control ? (cmd.shoot&&reachable&&aligned ? 2:1):0;
      out.shoot_freq=20;pub_->publish(out);
      if(drawer_->get_subscription_count() && (last_draw_==0||ns-last_draw_>=125000000)) {
        for(const auto & a:armors) for(size_t i=0;i<a.points.size();i++) {
          cv::circle(image,a.points[i],3,{255,0,255},-1);
          cv::putText(image,std::to_string(i),a.points[i]+cv::Point2f(4,-4),cv::FONT_HERSHEY_SIMPLEX,.5,{255,0,255},1);
        }
        cv::putText(image,"TEST-RV / "+tracker_->state()+" / "+std::to_string(armors.size()),{20,35},cv::FONT_HERSHEY_SIMPLEX,.8,{0,255,0},2);
        sensor_msgs::msg::CompressedImage drawn;drawn.header.stamp=msg->header.stamp;drawn.header.frame_id="camera_optical_frame";drawn.format="bgr8; jpeg compressed bgr8";
        cv::imencode(".jpg",image,drawn.data,{cv::IMWRITE_JPEG_QUALITY,85});drawer_->publish(drawn);last_draw_=ns;
      }
      RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),2000,"armors=%zu targets=%zu state=%s shoot_mode=%u stamp=%.3f",armors.size(),targets.size(),tracker_->state().c_str(),out.shoot_mode,stamp.seconds());
    } catch(const std::exception & e) { idle();RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Frame skipped: %s",e.what()); }
  }
  std::string config_;double speed_;int64_t last_stamp_=-1,last_draw_=0;bool active_=false;
  TimePoint last_arrival_;
  tf2_ros::Buffer buffer_;tf2_ros::TransformListener listener_;
  std::unique_ptr<auto_aim::Detector> detector_;std::unique_ptr<auto_aim::Solver> solver_;
  std::unique_ptr<auto_aim::Tracker> tracker_;std::unique_ptr<auto_aim::Aimer> aimer_;std::unique_ptr<auto_aim::Shooter> shooter_;
  rclcpp::Publisher<Command>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr drawer_;
  rclcpp::Subscription<shm_msgs::msg::Image2m>::SharedPtr sub_;rclcpp::TimerBase::SharedPtr watchdog_;
};
int main(int argc,char**argv) { rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<SimVision>());rclcpp::shutdown(); }
