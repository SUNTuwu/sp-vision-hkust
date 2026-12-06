// SP auto_buff simulation frontend: same ROS/shm image + IMU/TF bridge as
// sentry_sim.cpp, but runs the rune detector/tracker/aimer instead of armor.
#include <rclcpp/rclcpp.hpp>
#include <shm_msgs/msg/image2m.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <auto_aim_interfaces/msg/sentry_gimbal_command.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <yaml-cpp/yaml.h>
#include <limits>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <mutex>

#include <Eigen/Geometry>
#include <opencv2/opencv.hpp>

#include "io/sim_attitude.hpp"
#include "tasks/auto_buff/buff_aimer.hpp"
#include "tasks/auto_buff/buff_detector.hpp"
#include "tasks/auto_buff/buff_solver.hpp"
#include "tasks/auto_buff/buff_target.hpp"
#include "tasks/auto_buff/buff_type.hpp"
#include "tools/math_tools.hpp"

using Command = auto_aim_interfaces::msg::SentryGimbalCommand;
using TimePoint = std::chrono::steady_clock::time_point;

static TimePoint algorithm_time(int64_t ns)
{
  return TimePoint(std::chrono::nanoseconds(ns));
}
static Eigen::Matrix3d rotation(const geometry_msgs::msg::Transform & t)
{
  auto q = t.rotation;
  return Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
}
static Eigen::Vector3d position(const geometry_msgs::msg::Transform & t)
{
  return {t.translation.x, t.translation.y, t.translation.z};
}

class SimBuff : public rclcpp::Node
{
public:
  SimBuff() : Node("sp_buff_sim"), buffer_(get_clock()), listener_(buffer_)
  {
    if (!get_parameter("use_sim_time").as_bool())
      throw std::runtime_error("Simulation frontend requires use_sim_time=true");
    config_ = declare_parameter<std::string>("config", "configs/sentry_buff.yaml");
    speed_ = declare_parameter<double>("bullet_speed", 24.0);
    try {
      auto yaml = YAML::LoadFile(config_);
      if (yaml["rune_position"]) {
        rune_x_ = yaml["rune_position"][0].as<double>();
        rune_y_ = yaml["rune_position"][1].as<double>();
      }
    } catch (const std::exception &) {
      rune_x_ = 0.0;
      rune_y_ = 0.0;
    }
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/sim/ground_truth/odom", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        robot_x_ = m->pose.pose.position.x;
        robot_y_ = m->pose.pose.position.y;
        odom_arrival_ = std::chrono::steady_clock::now();
        have_odom_ = true;
      });
    detector_ = std::make_unique<auto_buff::Buff_Detector>(config_);
    solver_ = std::make_unique<auto_buff::Solver>(config_);
    target_ = std::make_unique<auto_buff::BigTarget>();
    aimer_ = std::make_unique<auto_buff::Aimer>(config_);

    imu_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions imu_options;
    imu_options.callback_group = imu_group_;
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/sim/main_gimbal/imu", rclcpp::SensorDataQoS().keep_last(512),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        if (m->orientation_covariance[0] < 0 || m->header.frame_id != "main_gimbal_imu_link") return;
        std::lock_guard<std::mutex> lock(imu_mutex_);
        auto q = m->orientation;
        imu_history_.push(rclcpp::Time(m->header.stamp).nanoseconds(),
                          Eigen::Quaterniond(q.w, q.x, q.y, q.z));
      }, imu_options);

    pub_ = create_publisher<Command>("/serial_driver/sentry_gimbal_command", 10);
    drawer_ = create_publisher<sensor_msgs::msg::CompressedImage>(
      "/buff_detector/compressed", rclcpp::SensorDataQoS().keep_last(1));
    sub_ = create_subscription<shm_msgs::msg::Image2m>(
      "/camera/image_raw", rclcpp::SensorDataQoS().keep_last(1),
      [this](shm_msgs::msg::Image2m::ConstSharedPtr msg) { receive(msg); });
    aim_sub_ = create_subscription<std_msgs::msg::Bool>("/sim/auto_aim/enabled", 10,
      [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        auto_aim_enabled_ = msg->data;
        if (!auto_aim_enabled_) idle();
      });
    watchdog_ = create_wall_timer(std::chrono::milliseconds(100), [this] {
      if (active_ && std::chrono::steady_clock::now() - last_arrival_ > std::chrono::milliseconds(500)) {
        idle();
        active_ = false;
      }
    });
    mode_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/sim/cv_mode", 10,
      [this](std_msgs::msg::Int32::ConstSharedPtr msg) {
        enabled_ = msg->data == 2;
        if (!enabled_) { idle(); filtered_main_yaw_ = std::numeric_limits<double>::quiet_NaN(); }
      });
    RCLCPP_INFO(get_logger(), "SP buff simulation frontend started");
  }

private:
  void idle()
  {
    Command c;
    c.header.stamp = now();
    c.forced_main_yaw_target = std::numeric_limits<float>::quiet_NaN();
    pub_->publish(c);
  }

  void receive(shm_msgs::msg::Image2m::ConstSharedPtr msg)
  {
    if (!enabled_ || !auto_aim_enabled_) return;
    const auto stamp = rclcpp::Time(msg->header.stamp);
    const auto ns = stamp.nanoseconds();
    if (last_stamp_ >= 0 && ns < last_stamp_) {
      last_stamp_ = -1;
      last_draw_ = 0;
      target_ = std::make_unique<auto_buff::BigTarget>();
    }
    if (ns == last_stamp_) return;
    last_stamp_ = ns;
    last_arrival_ = std::chrono::steady_clock::now();
    active_ = true;
    try {
      const std::string encoding(
        msg->encoding.data.begin(),
        msg->encoding.data.begin() + std::min<size_t>(msg->encoding.size, msg->encoding.data.size()));
      if (encoding != "bayer_rggb8" || !msg->width || !msg->height ||
          msg->step < msg->width || uint64_t(msg->step) * msg->height > msg->data.size())
        throw std::runtime_error("Invalid Bayer image");

      Eigen::Quaterniond world_from_imu;
      {
        std::lock_guard<std::mutex> lock(imu_mutex_);
        auto q = imu_history_.sample(ns);
        if (!q) throw std::runtime_error("No synchronized main-yaw IMU attitude");
        world_from_imu = *q;
      }
      auto imu_mount = buffer_.lookupTransform(
        "main_gimbal_link", "main_gimbal_imu_link", stamp, rclcpp::Duration::from_seconds(.06)).transform;
      Eigen::Matrix3d world_from_main =
        world_from_imu.toRotationMatrix() * rotation(imu_mount).transpose();
      auto mount = buffer_.lookupTransform(
        "main_gimbal_link", "gimbal_base", stamp, rclcpp::Duration::from_seconds(.06)).transform;
      auto camera = buffer_.lookupTransform(
        "main_gimbal_link", "camera_optical_frame", stamp, rclcpp::Duration::from_seconds(.06)).transform;
      auto barrel = buffer_.lookupTransform(
        "main_gimbal_link", "barrel_link", stamp, rclcpp::Duration::from_seconds(.06)).transform;
      solver_->set_camera_extrinsics(rotation(camera), position(camera));
      solver_->set_R_gimbal2world(Eigen::Quaterniond(world_from_main));

      cv::Mat raw(msg->height, msg->width, CV_8UC1,
                  const_cast<uint8_t *>(msg->data.data()), msg->step), image;
      cv::cvtColor(raw, image, cv::COLOR_BayerRGGB2BGR);
      auto power = detector_->detect(image);
      solver_->solve(power);
      auto t = algorithm_time(ns);
      target_->get_target(power, t);
      auto target_copy = *target_;
      auto cmd = aimer_->aim(target_copy, t, speed_, true, algorithm_time(now().nanoseconds()));

      const Eigen::Matrix3d world_from_barrel = world_from_main * rotation(barrel);
      const auto motors = io::motor_angles(world_from_main * rotation(mount), cmd.yaw, cmd.pitch);
      const bool reachable = std::isfinite(cmd.yaw) && std::isfinite(cmd.pitch) &&
                             std::abs(motors[0]) <= M_PI / 4 && std::abs(motors[1]) <= M_PI / 3;
      const bool aligned =
        world_from_barrel.col(0).dot(io::aim_direction(cmd.yaw, cmd.pitch)) > std::cos(.015);

      Command out;
      out.header.stamp = now();
      out.header.frame_id = "main_gimbal_link";
      // The rune is a fixed field device: point the main gimbal at its known
      // map position and let the detected petal drive only the small gimbal.
      double forced_main = std::numeric_limits<double>::quiet_NaN();
      {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        if (have_odom_ && std::chrono::steady_clock::now() - odom_arrival_ <
                            std::chrono::milliseconds(500)) {
          const double bearing = std::atan2(rune_y_ - robot_y_, rune_x_ - robot_x_);
          if (!std::isfinite(filtered_main_yaw_)) {
            filtered_main_yaw_ = bearing;
          } else {
            const double delta = std::atan2(std::sin(bearing - filtered_main_yaw_),
                                            std::cos(bearing - filtered_main_yaw_));
            filtered_main_yaw_ += 0.25 * delta;
          }
          forced_main = filtered_main_yaw_;
        }
      }
      out.forced_main_yaw_target = static_cast<float>(forced_main);
      out.target_yaw = motors[0];
      out.target_pitch = motors[1];
      out.main_target_yaw = 0;
      out.shoot_mode = cmd.control ? (cmd.shoot && reachable && aligned ? 2 : 1) : 0;
      out.shoot_freq = 20;
      pub_->publish(out);

      if (drawer_->get_subscription_count() && (last_draw_ == 0 || ns - last_draw_ >= 125000000)) {
        cv::putText(image, power.has_value() ? "buff detected" : "buff none",
                    {20, 35}, cv::FONT_HERSHEY_SIMPLEX, .8, {0, 255, 0}, 2);
        sensor_msgs::msg::CompressedImage drawn;
        drawn.header.stamp = msg->header.stamp;
        drawn.header.frame_id = "camera_optical_frame";
        drawn.format = "bgr8; jpeg compressed bgr8";
        cv::imencode(".jpg", image, drawn.data, {cv::IMWRITE_JPEG_QUALITY, 85});
        drawer_->publish(drawn);
        last_draw_ = ns;
      }
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                           "buff=%d shoot_mode=%u motors=(%.3f,%.3f) stamp=%.3f",
                           power.has_value() ? 1 : 0, out.shoot_mode, motors[0], motors[1], stamp.seconds());
    } catch (const std::exception & e) {
      idle();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Frame skipped: %s", e.what());
    }
  }

  bool auto_aim_enabled_ = true;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr aim_sub_;
  bool enabled_ = false;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr mode_sub_;
  std::string config_;
  double speed_;
  io::AttitudeHistory imu_history_;
  std::mutex imu_mutex_;
  rclcpp::CallbackGroup::SharedPtr imu_group_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  std::unique_ptr<auto_buff::Buff_Detector> detector_;
  std::unique_ptr<auto_buff::Solver> solver_;
  std::unique_ptr<auto_buff::BigTarget> target_;
  std::unique_ptr<auto_buff::Aimer> aimer_;
  rclcpp::Publisher<Command>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr drawer_;
  rclcpp::Subscription<shm_msgs::msg::Image2m>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  int64_t last_stamp_ = -1, last_draw_ = 0;
  bool active_ = false;
  TimePoint last_arrival_;
  double filtered_main_yaw_ = std::numeric_limits<double>::quiet_NaN();
  double rune_x_ = 0.0, rune_y_ = 0.0;
  double robot_x_ = 0.0, robot_y_ = 0.0;
  std::mutex odom_mutex_;
  TimePoint odom_arrival_;
  bool have_odom_ = false;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  auto node = std::make_shared<SimBuff>();
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
}
