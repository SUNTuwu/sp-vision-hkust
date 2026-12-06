// ROS-only frontend: the hardware camera and serial entrypoints remain unchanged.
#include <rclcpp/rclcpp.hpp>
#include <shm_msgs/msg/image2m.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <auto_aim_interfaces/msg/sentry_gimbal_command.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <yaml-cpp/yaml.h>
#include <limits>
#include <mutex>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include "io/sim_attitude.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/yolo.hpp"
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
  SimVision() : Node("sp_vision_sim"), buffer_(get_clock()), listener_(buffer_) {
    if (!get_parameter("use_sim_time").as_bool()) throw std::runtime_error("Simulation frontend requires use_sim_time=true");
    config_=declare_parameter<std::string>("config", "configs/sentry_sim.yaml");
    speed_=declare_parameter<double>("bullet_speed",24.0);
    detector_name_=declare_parameter<std::string>("detector", "traditional");
    if(detector_name_=="traditional") detector_=std::make_unique<auto_aim::Detector>(config_,false);
    else if(detector_name_=="yolo") yolo_=std::make_unique<auto_aim::YOLO>(config_,false);
    else throw std::runtime_error("detector must be traditional or yolo");
    RCLCPP_INFO(get_logger(), "Detector backend: %s", detector_name_.c_str());
    solver_=std::make_unique<auto_aim::Solver>(config_);
    reset_tracker();
    color_sub_=create_subscription<std_msgs::msg::UInt8>("/sim/enemy_color",rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::UInt8::ConstSharedPtr msg) {
        if(msg->data>1 || msg->data==enemy_color_) return;
        enemy_color_=msg->data;reset_tracker();
        RCLCPP_INFO(get_logger(), "Enemy color: %s", enemy_color_==0 ? "red" : "blue");
      });
    imu_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions imu_options;imu_options.callback_group=imu_group_;
    imu_sub_=create_subscription<sensor_msgs::msg::Imu>("/sim/main_gimbal/imu",rclcpp::SensorDataQoS().keep_last(512),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        if(m->orientation_covariance[0]<0 || m->header.frame_id!="main_gimbal_imu_link") return;
        std::lock_guard<std::mutex> lock(imu_mutex_);
        auto q=m->orientation;imu_history_.push(rclcpp::Time(m->header.stamp).nanoseconds(),Eigen::Quaterniond(q.w,q.x,q.y,q.z));
      },imu_options);
    attitude_pub_=create_publisher<geometry_msgs::msg::QuaternionStamped>("/sp_vision/barrel_attitude",10);
    pub_=create_publisher<Command>("/serial_driver/sentry_gimbal_command",10);
    drawer_=create_publisher<sensor_msgs::msg::CompressedImage>("/armor_detector/armor_final/compressed",rclcpp::SensorDataQoS().keep_last(1));
    sub_=create_subscription<shm_msgs::msg::Image2m>("/camera/image_raw",rclcpp::SensorDataQoS().keep_last(1),[this](shm_msgs::msg::Image2m::ConstSharedPtr msg){receive(msg);});
    mode_sub_=create_subscription<std_msgs::msg::Int32>("/sim/cv_mode",10,
      [this](std_msgs::msg::Int32::ConstSharedPtr msg) {
        enabled_=msg->data==0;
        if(!enabled_) { idle(); reset_tracker(); }
      });
    aim_sub_ = create_subscription<std_msgs::msg::Bool>("/sim/auto_aim/enabled", 10,
      [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        auto_aim_enabled_ = msg->data;
        if (!auto_aim_enabled_) idle();
      });
    watchdog_=create_wall_timer(std::chrono::milliseconds(100),[this]{
      if (active_ && std::chrono::steady_clock::now()-last_arrival_>std::chrono::milliseconds(500)) { idle(); active_=false; }
    });
  }
 private:
  void reset_tracker() {
    tracker_=std::make_unique<auto_aim::Tracker>(config_,*solver_);
    tracker_->set_enemy_color(enemy_color_==0 ? auto_aim::Color::red : auto_aim::Color::blue);
    aimer_=std::make_unique<auto_aim::Aimer>(config_);
    shooter_=std::make_unique<auto_aim::Shooter>(config_);
  }
  void idle() {
    Command c; c.header.stamp=now(); c.forced_main_yaw_target=std::numeric_limits<float>::quiet_NaN();pub_->publish(c);
  }
  void receive(shm_msgs::msg::Image2m::ConstSharedPtr msg) {
    if(!enabled_ || !auto_aim_enabled_) return;
    const auto stamp=rclcpp::Time(msg->header.stamp); const auto ns=stamp.nanoseconds();
    if (last_stamp_>=0 && ns<last_stamp_) { reset_tracker(); last_draw_=0; }
    if (ns==last_stamp_) return;
    last_stamp_=ns; last_arrival_=std::chrono::steady_clock::now();active_=true;
    try {
      const std::string encoding(msg->encoding.data.begin(),msg->encoding.data.begin()+std::min<size_t>(msg->encoding.size,msg->encoding.data.size()));
      if(encoding!="bayer_rggb8" || !msg->width || !msg->height || msg->step<msg->width || uint64_t(msg->step)*msg->height>msg->data.size()) throw std::runtime_error("Invalid Bayer image");
      Eigen::Quaterniond world_from_imu;
      { std::lock_guard<std::mutex> lock(imu_mutex_);auto q=imu_history_.sample(ns);
        if(!q) throw std::runtime_error("No synchronized main-yaw IMU attitude");world_from_imu=*q; }
      auto imu_mount=buffer_.lookupTransform("main_gimbal_link","main_gimbal_imu_link",stamp,rclcpp::Duration::from_seconds(.06)).transform;
      Eigen::Matrix3d world_from_main=world_from_imu.toRotationMatrix()*rotation(imu_mount).transpose();
      auto mount=buffer_.lookupTransform("main_gimbal_link","gimbal_base",stamp,rclcpp::Duration::from_seconds(.06)).transform;
      // Dynamic TF is reconstructed from actual yaw AND pitch encoder states,
      // not desired motor angles. Fixed geometry comes from the tunnel URDF.
      auto camera=buffer_.lookupTransform("main_gimbal_link","camera_optical_frame",stamp,rclcpp::Duration::from_seconds(.06)).transform;
      auto barrel=buffer_.lookupTransform("main_gimbal_link","barrel_link",stamp,rclcpp::Duration::from_seconds(.06)).transform;
      solver_->set_camera_extrinsics(rotation(camera),position(camera));
      solver_->set_R_gimbal2world(Eigen::Quaterniond(world_from_main));
      const Eigen::Matrix3d world_from_barrel=world_from_main*rotation(barrel);
      geometry_msgs::msg::QuaternionStamped barrel_attitude;
      barrel_attitude.header.stamp=msg->header.stamp;barrel_attitude.header.frame_id="sim_world";
      Eigen::Quaterniond bq(world_from_barrel);
      barrel_attitude.quaternion.w=bq.w();barrel_attitude.quaternion.x=bq.x();barrel_attitude.quaternion.y=bq.y();barrel_attitude.quaternion.z=bq.z();
      attitude_pub_->publish(barrel_attitude);
      cv::Mat raw(msg->height,msg->width,CV_8UC1,const_cast<uint8_t*>(msg->data.data()),msg->step),image;
      cv::cvtColor(raw,image,cv::COLOR_BayerRGGB2BGR);
      auto armors=yolo_ ? yolo_->detect(image) : detector_->detect(image);
      for(auto & a:armors) a.priority=auto_aim::ArmorPriority::first;
      auto targets=tracker_->track(armors,algorithm_time(ns));
      io::Command cmd{false,false,0,0};
      if(!targets.empty()) cmd=aimer_->aim(targets,algorithm_time(ns),speed_,true,algorithm_time(now().nanoseconds()),world_from_main*position(barrel));
      auto angles=tools::eulers(world_from_barrel,2,1,0);
      cmd.shoot=shooter_->shoot(cmd,*aimer_,targets,angles);
      Command out;out.header.stamp=now();out.header.frame_id="main_gimbal_link";
      out.forced_main_yaw_target=std::numeric_limits<float>::quiet_NaN();
      const auto motors=io::motor_angles(world_from_main*rotation(mount),cmd.yaw,cmd.pitch);
      out.target_yaw=motors[0];out.target_pitch=motors[1];out.main_target_yaw=0;
      const bool reachable=std::isfinite(cmd.yaw)&&std::isfinite(cmd.pitch)&&std::abs(motors[0])<=M_PI/4&&std::abs(motors[1])<=M_PI/3;
      // A yaw-only gate is insufficient when the pitch actuator is still moving.
      const bool aligned=world_from_barrel.col(0).dot(io::aim_direction(cmd.yaw,cmd.pitch))>std::cos(.015);
      out.shoot_mode=cmd.control ? (cmd.shoot&&reachable&&aligned ? 2:1):0;
      out.shoot_freq=20;pub_->publish(out);
      if(drawer_->get_subscription_count() && (last_draw_==0||ns-last_draw_>=125000000)) {
        for(const auto & a:armors) for(size_t i=0;i<a.points.size();i++) {
          cv::circle(image,a.points[i],3,{255,0,255},-1);
          cv::putText(image,std::to_string(i),a.points[i]+cv::Point2f(4,-4),cv::FONT_HERSHEY_SIMPLEX,.5,{255,0,255},1);
        }
        cv::putText(image,"sp_vision / "+detector_name_+" / "+tracker_->state()+" / "+std::to_string(armors.size()),{20,35},cv::FONT_HERSHEY_SIMPLEX,.8,{0,255,0},2);
        sensor_msgs::msg::CompressedImage drawn;drawn.header.stamp=msg->header.stamp;drawn.header.frame_id="camera_optical_frame";drawn.format="bgr8; jpeg compressed bgr8";
        cv::imencode(".jpg",image,drawn.data,{cv::IMWRITE_JPEG_QUALITY,85});drawer_->publish(drawn);last_draw_=ns;
      }
      RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),2000,"armors=%zu targets=%zu state=%s shoot_mode=%u stamp=%.3f",armors.size(),targets.size(),tracker_->state().c_str(),out.shoot_mode,stamp.seconds());
    } catch(const std::exception & e) { idle();RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Frame skipped: %s",e.what()); }
  }
  bool auto_aim_enabled_ = true;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr aim_sub_;
  bool enabled_=true;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr mode_sub_;
  uint8_t enemy_color_=0;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr color_sub_;
  io::AttitudeHistory imu_history_;std::mutex imu_mutex_;
  rclcpp::CallbackGroup::SharedPtr imu_group_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<geometry_msgs::msg::QuaternionStamped>::SharedPtr attitude_pub_;
  std::unique_ptr<auto_aim::YOLO> yolo_;std::string detector_name_;
  std::string config_;double speed_;int64_t last_stamp_=-1,last_draw_=0;bool active_=false;
  TimePoint last_arrival_;
  tf2_ros::Buffer buffer_;tf2_ros::TransformListener listener_;
  std::unique_ptr<auto_aim::Detector> detector_;std::unique_ptr<auto_aim::Solver> solver_;
  std::unique_ptr<auto_aim::Tracker> tracker_;std::unique_ptr<auto_aim::Aimer> aimer_;std::unique_ptr<auto_aim::Shooter> shooter_;
  rclcpp::Publisher<Command>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr drawer_;
  rclcpp::Subscription<shm_msgs::msg::Image2m>::SharedPtr sub_;rclcpp::TimerBase::SharedPtr watchdog_;
};
int main(int argc,char**argv) { rclcpp::init(argc,argv);rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),2);auto node=std::make_shared<SimVision>();executor.add_node(node);executor.spin();rclcpp::shutdown(); }
