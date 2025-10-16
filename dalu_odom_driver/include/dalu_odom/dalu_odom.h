#ifndef INCLUDE_DALU_ODOM_NODE_H_
#define INCLUDE_DALU_ODOM_NODE_H_

#include "builtin_interfaces/msg/time.hpp"
#include <algorithm>
#include <bitset>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int16.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"

// 聚合帧消息
#include "dalu_odom_msgs/msg/praser.hpp"

namespace dalu {

class Odometry : public rclcpp::Node {
public:
  enum OdomType {
    SIX_WHEEL_MODE = 0,
    BORDER_FOUR_WHEEL_MODE,
    MIDDLE_TWO_WHEELS_MODE
  };

  Odometry();
  ~Odometry();

private:
  // ---------------- ROS 通道 ----------------
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Subscription<dalu_odom_msgs::msg::Praser>::SharedPtr praser_sub_;

  // ---------------- 配置参数 ----------------
  std::string topic_name_;
  std::string odom_frame_;
  std::string base_frame_;
  OdomType odom_type_{BORDER_FOUR_WHEEL_MODE};

  bool pub_tf_{false};
  bool use_hall_{true};
  bool use_filter_{true};
  bool reverse_encoder_{false};

  double wheel_track_{0.57};
  double wheel_diameter_{0.146};
  int encoder_resolution_{336}; // 每圈脉冲（真实 ticks/rev）
  int encoder_modulus_{256}; // 环形取模（>0 表示环形；<=0 表示线性计数）
  int count_diff_limit_{125};   // 单帧Δtick限幅
  double meters_per_tick_{0.0}; // 由直径 & ticks/rev 计算
  double vx_filt_{0.0};
  double vth_filt_{0.0};
  bool have_v_filt_{false};
  double vel_alpha_;
  double expected_hz_{10.0};
  double tiny_dt_ratio_{0.2};
  rclcpp::Duration hold_time_; // 0.2s

  // ---- ZUPT 参数（在 .cpp 里 declare/get，可在线调）----
  double zupt_tick_thresh_{2.0}; // tick 门限
  double zupt_v_thresh_{0.05};   // 线速度门限 m/s
  double zupt_w_thresh_{0.05};   // 角速度门限 rad/s
  // ZUPT 衰减时间常数（指数衰减系数 a = exp(-dt/τ)）
  double zupt_tau_lin_{0.10}; // 线速度 τ（秒），越小衰减越快
  double zupt_tau_ang_{0.10}; // 角速度 τ（秒）
  // 钳零阈值（更快归零、防止长尾）
  double filt_zero_lin_{1e-3}; // m/s
  double filt_zero_ang_{1e-3}; // rad/s

  // ---- dt 限帽（偶发大步时防止一次跳太远；在 .cpp 使用）----
  double dt_cap_{0.5}; // seconds

  // ---------------- 里程计状态 ----------------
  // 位姿
  double x_{0.0}, y_{0.0}, th_{0.0};
  // 速度（base_link x 与 yaw）
  double vx_{0.0}, vth_{0.0};

  // 均值位移（由 *Mode() 计算：单位=米）
  double left_deltas_average_{0.0};
  double right_deltas_average_{0.0};

  // ---------------- 名称索引/计数基线 ----------------
  int i_lf_{-1}, i_l_{-1}, i_lr_{-1}, i_rf_{-1}, i_r_{-1}, i_rr_{-1};
  // 若上游 names 变化，可用它触发重建
  size_t last_names_size_{0};

  uint32_t former_left_front_counter_{0};
  uint32_t former_left_counter_{0};
  uint32_t former_left_rear_counter_{0};
  uint32_t former_right_front_counter_{0};
  uint32_t former_right_counter_{0};
  uint32_t former_right_rear_counter_{0};

  // 时间基线（注意：不要在成员处强行指定 RCL_ROS_TIME，保持默认构造）
  rclcpp::Time prev_stamp_;
  bool have_prev_{false};

  rclcpp::Time prev_integ_time_;
  bool have_prev_integ_{false};

  // 坏 dt 计数、最近接收时间
  int bad_dt_counter_{0};
  rclcpp::Time last_rx_node_time_; // 默认构造，实际在 .cpp 用 now() 赋值

  // ---------------- 多线程：回调仅收帧；工作线程计算发布 ----------------
  std::thread worker_;
  std::mutex mtx_;
  std::condition_variable cv_;
  std::shared_ptr<dalu_odom_msgs::msg::Praser> latest_; // 最新帧（可能为空）
  bool stop_{false};

  // ---------------- 舵角（度） ----------------
  int16_t left_front_servo_angle_{0};
  int16_t left_servo_angle_{0}; // 中轮（若无舵角可忽略）
  int16_t left_rear_servo_angle_{0};
  int16_t right_front_servo_angle_{0};
  int16_t right_servo_angle_{0}; // 中轮
  int16_t right_rear_servo_angle_{0};

  // ---- 四元数半球一致化（避免符号翻转；在 publish 中使用）----
  tf2::Quaternion last_q_;
  bool have_last_q_{false};

  // ---------------- 回调/线程/计算/发布 ----------------
  void praserCallback(const dalu_odom_msgs::msg::Praser &msg);

  void workerLoop_();

  void processOne_(const dalu_odom_msgs::msg::Praser &msg_local);

  void calculateDeltas(const dalu_odom_msgs::msg::Praser &msg_local);
  void middleTwoWheelsMode(const dalu_odom_msgs::msg::Praser &msg_local);
  void borderFourWheelsMode(const dalu_odom_msgs::msg::Praser &msg_local);
  void sixWheelsMode(const dalu_odom_msgs::msg::Praser &msg_local);

  void publishOdomAndTF_(const rclcpp::Time &stamp);

  // 环形差分（模 m 的最短有符号差）/ 线性差分兼容
  inline int unwrap_mod_diff_(uint32_t cur, uint32_t prev) const noexcept {
    const int m = encoder_modulus_;
    if (m <= 0) {
      // 线性计数：允许跨多圈，直接做有符号差
      return static_cast<int>(cur) - static_cast<int>(prev);
    }
    int d = static_cast<int>(cur) - static_cast<int>(prev);
    d = ((d % m) + m) % m; // [0, m)
    const int half = m / 2;
    if (d > half)
      d -= m; // (-m/2, m/2]
    return d;
  }

  inline std::pair<int, bool> diff_with_filter_(uint32_t cur,
                                                uint32_t prev) const noexcept {
    const int d = unwrap_mod_diff_(cur, prev);
    const bool ok = std::abs(d) <= count_diff_limit_;
    return {d, ok};
  }

  inline rclcpp::Time
  to_node_time(const builtin_interfaces::msg::Time &t) const {
    return rclcpp::Time(t, this->get_clock()->get_clock_type());
  }

  inline void normalizeYaw_(double &a) const noexcept {
    if (a > M_PI)
      a -= 2.0 * M_PI;
    if (a <= -M_PI)
      a += 2.0 * M_PI;
  }
};

} // namespace dalu

#endif /* INCLUDE_DALU_ODOM_NODE_H_ */
