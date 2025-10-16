/*
 * dalu_odom_node.cpp
 *
 *  Created on: Jul 15, 2025
 *      Author: Wangcy
 */
#include <dalu_odom/dalu_odom.h>

using namespace dalu;
using namespace std;
Odometry::Odometry()
    : Node("dl_odometry_node"), odom_type_(BORDER_FOUR_WHEEL_MODE),
      pub_tf_(false),
      hold_time_(rclcpp::Duration::from_seconds(0.2))
      ,
      use_hall_(true), use_filter_(false), reverse_encoder_(false),
      wheel_track_(0.555), wheel_diameter_(0.16), encoder_resolution_(336),
      encoder_modulus_(256), count_diff_limit_(125), meters_per_tick_(0.0),
      vx_filt_(0.0), vth_filt_(0.0), have_v_filt_(false), expected_hz_(10.0),
      tiny_dt_ratio_(0.20)
      ,
      x_(0.0), y_(0.0), th_(0.0), vx_(0.0), vth_(0.0),
      left_deltas_average_(0.0), right_deltas_average_(0.0)
      ,
      prev_stamp_(rclcpp::Time(0, 0, get_clock()->get_clock_type())),
      have_prev_(false),
      prev_integ_time_(rclcpp::Time(0, 0, get_clock()->get_clock_type())),
      have_prev_integ_(false), bad_dt_counter_(0),
      last_rx_node_time_(rclcpp::Time(0, 0, get_clock()->get_clock_type()))

      ,
      latest_(nullptr), stop_(false) {

  this->declare_parameter<std::string>("base_frame", "base_link");
  this->declare_parameter<std::string>("odom_topic", "odom");
  this->declare_parameter<std::string>("odom_frame", "odom");
  this->declare_parameter<std::string>("praser_topic", "praser_data");

  this->declare_parameter<double>("wheel_diameter", wheel_diameter_);
  this->declare_parameter<double>("wheel_track", wheel_track_);
  this->declare_parameter<int>("encoder_resolution", encoder_resolution_);
  this->declare_parameter<int>("encoder_modulus", encoder_modulus_);
  this->declare_parameter<int>("ticks_per_rev", encoder_resolution_);
  this->declare_parameter<bool>("reverse_encoder", reverse_encoder_);
  this->declare_parameter<bool>("use_hall", use_hall_);
  this->declare_parameter<bool>("pub_tf", false);
  this->declare_parameter<bool>("use_filter", use_filter_);
  this->declare_parameter<double>("expected_hz", expected_hz_);
  this->declare_parameter<double>("tiny_dt_ratio", 0.06);
  this->declare_parameter<double>("vel_alpha", 0.3);
  this->declare_parameter<double>("max_speed", 2.0);
  this->declare_parameter<double>("zupt_tick_thresh", zupt_tick_thresh_);
  this->declare_parameter<double>("zupt_v_thresh", zupt_v_thresh_);
  this->declare_parameter<double>("zupt_w_thresh", zupt_w_thresh_);
  this->declare_parameter<double>("zupt_tau_lin", zupt_tau_lin_);
  this->declare_parameter<double>("zupt_tau_ang", zupt_tau_ang_);
  this->declare_parameter<double>("filt_zero_lin", filt_zero_lin_);
  this->declare_parameter<double>("filt_zero_ang", filt_zero_ang_);
  this->declare_parameter<double>("dt_cap", dt_cap_);
  this->get_parameter("zupt_tick_thresh", zupt_tick_thresh_);
  this->get_parameter("zupt_v_thresh", zupt_v_thresh_);
  this->get_parameter("zupt_w_thresh", zupt_w_thresh_);
  this->get_parameter("zupt_tau_lin", zupt_tau_lin_);
  this->get_parameter("zupt_tau_ang", zupt_tau_ang_);
  this->get_parameter("filt_zero_lin", filt_zero_lin_);
  this->get_parameter("filt_zero_ang", filt_zero_ang_);
  this->get_parameter("dt_cap", dt_cap_);
  this->get_parameter("odom_topic", topic_name_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  std::string praser_topic = "praser_data";
  this->get_parameter("praser_topic", praser_topic);

  this->get_parameter("wheel_diameter", wheel_diameter_);
  this->get_parameter("wheel_track", wheel_track_);
  this->get_parameter("encoder_resolution", encoder_resolution_);
  this->get_parameter("encoder_modulus", encoder_modulus_);
  int ticks_per_rev = encoder_resolution_;
  this->get_parameter("ticks_per_rev", ticks_per_rev);

  this->get_parameter("reverse_encoder", reverse_encoder_);
  this->get_parameter("use_hall", use_hall_);
  this->get_parameter("pub_tf", pub_tf_);
  this->get_parameter("use_filter", use_filter_);
  this->get_parameter("expected_hz", expected_hz_);
  this->get_parameter("tiny_dt_ratio", tiny_dt_ratio_);
  this->get_parameter("vel_alpha", vel_alpha_);
  double max_speed{2.0};
  this->get_parameter("max_speed", max_speed);

  // ---------- 参数健壮性处理 ----------
  if (encoder_resolution_ <= 0) {
    RCLCPP_ERROR(get_logger(), "encoder_resolution must be > 0, got %d",
                 encoder_resolution_);
    encoder_resolution_ = 1;
  }
  if (encoder_modulus_ <= 0) {
    RCLCPP_WARN(get_logger(), "encoder_modulus <= 0, set to 256 by default");
    encoder_modulus_ = 256;
  }
  if (ticks_per_rev <= 0) {
    RCLCPP_WARN(get_logger(),
                "ticks_per_rev <= 0, fallback to encoder_modulus (%d)",
                encoder_modulus_);
    ticks_per_rev = encoder_modulus_;
  }
  tiny_dt_ratio_ = std::clamp(tiny_dt_ratio_, 0.05, 0.9);

  // ---------- 里程常数 ----------
  meters_per_tick_ =
      wheel_diameter_ * M_PI / static_cast<double>(ticks_per_rev);

  // ---------- Δtick 限幅默认 ----------
  const double hz = std::max(1e-3, expected_hz_);
  const double T = 1.0 / hz;
  const double ticks_per_meter =
      (meters_per_tick_ > 0.0) ? (1.0 / meters_per_tick_) : 1e9;
  int auto_limit =
      static_cast<int>(std::ceil(max_speed * T * ticks_per_meter * 3.0));
  int half_mod = std::max(1, encoder_modulus_ / 2);
  auto_limit = std::clamp(auto_limit, 4, half_mod);
  this->declare_parameter<int>("count_diff_limit", auto_limit);
  this->get_parameter("count_diff_limit", count_diff_limit_);

  int odom_type = static_cast<int>(odom_type_);
  this->declare_parameter<int>("odom_type", odom_type);
  this->get_parameter("odom_type", odom_type);
  odom_type_ = static_cast<OdomType>(odom_type);

  RCLCPP_INFO(get_logger(),
              "wheel_diameter: %.3f, wheel_track: %.3f, use_hall: %s, "
              "encoder_resolution: %d, encoder_modulus: %d, ticks_per_rev: %d, "
              "meters_per_tick: %.6f, expected_hz: %.2f, tiny_dt_ratio: %.2f, "
              "max_speed: %.2f, count_diff_limit: %d, odom_type: %d",
              wheel_diameter_, wheel_track_, use_hall_ ? "true" : "false",
              encoder_resolution_, encoder_modulus_, ticks_per_rev,
              meters_per_tick_, expected_hz_, tiny_dt_ratio_, max_speed,
              count_diff_limit_, odom_type);

  // ---------- 发布器 ----------
  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(topic_name_, 10);

  // ---------- 订阅器（与你上游一致：RELIABLE + KEEP_LAST(10)） ----------
  auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
  praser_sub_ = this->create_subscription<dalu_odom_msgs::msg::Praser>(
      praser_topic, qos,
      std::bind(&Odometry::praserCallback, this, std::placeholders::_1));

  // ---------- TF ----------
  broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
  if (pub_tf_) {
    RCLCPP_INFO(get_logger(), "Need pub tf");
  } else {
    RCLCPP_INFO(get_logger(), "Not need pub tf");
  }

  // ---------- 启动工作线程（回调只收数据，后台计算/发布） ----------
  worker_ = std::thread(&Odometry::workerLoop_, this);
}
Odometry::~Odometry() {
  {
    std::lock_guard<std::mutex> lk(mtx_);
    stop_ = true;
  }
  cv_.notify_all();
  if (worker_.joinable())
    worker_.join();
}
void Odometry::praserCallback(const dalu_odom_msgs::msg::Praser &msg) {
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!latest_)
      latest_ = std::make_shared<dalu_odom_msgs::msg::Praser>(msg);
    else
      *latest_ = msg;                 // 覆盖为最新
    last_rx_node_time_ = this->now(); // 记录最近接收时间
  }
  cv_.notify_one(); // 唤醒 worker
}

void Odometry::workerLoop_() {
  using clock = std::chrono::steady_clock;
  const double hz = std::max(1e-3, expected_hz_);
  const auto step = std::chrono::duration<double>(1.0 / hz);
  auto next = clock::now() + step;

  auto cur = std::make_shared<dalu_odom_msgs::msg::Praser>();

  while (rclcpp::ok()) {
    bool got_new = false;
    {
      std::unique_lock<std::mutex> lk(mtx_);
      // 到时或收到新帧就醒
      cv_.wait_until(lk, next, [&] { return stop_ || latest_ != nullptr; });
      if (stop_)
        break;
      if (latest_) {
        *cur = *latest_;
        latest_.reset();
        got_new = true;
      }
    }

    if (got_new) {
      processOne_(*cur); // 只更新内部状态，不发布
    } else {
      const rclcpp::Time now = this->now();
      std::lock_guard<std::mutex> lk(mtx_);
      if (have_prev_ && ((now - last_rx_node_time_) > hold_time_)) {
        vx_ = vth_ = 0.0;
        if (have_v_filt_) {
          vx_filt_ = vth_filt_ = 0.0;
        }
      }
    }

    // 统一每周期发布一次
    rclcpp::Time stamp;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      stamp =
          have_prev_ ? prev_stamp_ : this->now(); // 用最近处理过的消息戳更一致
    }
    publishOdomAndTF_(stamp);

    // 推进下一拍；若落后太多，丢弃欠账
    next += step;
    auto now = clock::now();
    if (now > next + step)
      next = now + step;
  }
}

void Odometry::processOne_(const dalu_odom_msgs::msg::Praser &msg_local) {
  // 若上游 names 长度变化，强制重建索引
  if (last_names_size_ != msg_local.names.size()) {
    i_lf_ = i_l_ = i_lr_ = i_rf_ = i_r_ = i_rr_ = -1;
    last_names_size_ = msg_local.names.size();
  }

  // 1) 首次建立 names 索引 
  auto find_index = [&](std::initializer_list<const char *> aliases) -> int {
    for (auto name : aliases) {
      auto it = std::find(msg_local.names.begin(), msg_local.names.end(),
                          std::string(name));
      if (it != msg_local.names.end())
        return static_cast<int>(std::distance(msg_local.names.begin(), it));
    }
    return -1;
  };

  if (i_lf_ < 0 || i_l_ < 0 || i_lr_ < 0 || i_rf_ < 0 || i_r_ < 0 ||
      i_rr_ < 0) {
    if (i_lf_ < 0)
      i_lf_ = find_index(
          {"left_front_hall_counter", "left_front", "lf_hall", "lf"});
    if (i_l_ < 0)
      i_l_ = find_index(
          {"left_hall_counter", "left_middle", "left", "l_hall", "l"});
    if (i_lr_ < 0)
      i_lr_ =
          find_index({"left_rear_hall_counter", "left_rear", "lr_hall", "lr"});
    if (i_rf_ < 0)
      i_rf_ = find_index(
          {"right_front_hall_counter", "right_front", "rf_hall", "rf"});
    if (i_r_ < 0)
      i_r_ = find_index(
          {"right_hall_counter", "right_middle", "right", "r_hall", "r"});
    if (i_rr_ < 0)
      i_rr_ = find_index(
          {"right_rear_hall_counter", "right_rear", "rr_hall", "rr"});
    if (i_lf_ < 0 || i_l_ < 0 || i_lr_ < 0 || i_rf_ < 0 || i_r_ < 0 ||
        i_rr_ < 0) {
      RCLCPP_WARN(this->get_logger(),
                  "Praser.names 不完整/别名不匹配，忽略本帧 (lf=%d l=%d lr=%d "
                  "rf=%d r=%d rr=%d)",
                  i_lf_, i_l_, i_lr_, i_rf_, i_r_, i_rr_);
      return;
    }
  }

  // 基本边界检查 
  auto ok_hall = [&](int idx) -> bool {
    return idx >= 0 && static_cast<size_t>(idx) < msg_local.hall.size();
  };
  if (!ok_hall(i_lf_) || !ok_hall(i_l_) || !ok_hall(i_lr_) || !ok_hall(i_rf_) ||
      !ok_hall(i_r_) || !ok_hall(i_rr_)) {
    RCLCPP_WARN(this->get_logger(),
                "Praser.hall 大小不足 (hall.size=%zu, 需要: %d %d %d %d %d "
                "%d)，忽略本帧",
                msg_local.hall.size(), i_lf_, i_l_, i_lr_, i_rf_, i_r_, i_rr_);
    return;
  }
  if (odom_type_ != MIDDLE_TWO_WHEELS_MODE) {
    auto ok_servo = [&](int idx) -> bool {
      return idx >= 0 &&
             static_cast<size_t>(idx) < msg_local.servo_angle.size();
    };
    bool need_middle = (odom_type_ == SIX_WHEEL_MODE);
    bool servo_ok = ok_servo(i_lf_) && ok_servo(i_lr_) && ok_servo(i_rf_) &&
                    ok_servo(i_rr_);
    if (need_middle)
      servo_ok = servo_ok && ok_servo(i_l_) && ok_servo(i_r_);
    if (!servo_ok) {
      RCLCPP_WARN(this->get_logger(),
                  "Praser.servo_angle 大小不足 (servo_angle.size=%zu, "
                  "模式=%d)，忽略本帧",
                  msg_local.servo_angle.size(), static_cast<int>(odom_type_));
      return;
    }
  }

  //首帧建立计数基线
  const rclcpp::Time msg_t = to_node_time(msg_local.header.stamp);
  if (!have_prev_) {
    former_left_front_counter_ = msg_local.hall[i_lf_].data;
    former_left_counter_ = msg_local.hall[i_l_].data;
    former_left_rear_counter_ = msg_local.hall[i_lr_].data;
    former_right_front_counter_ = msg_local.hall[i_rf_].data;
    former_right_counter_ = msg_local.hall[i_r_].data;
    former_right_rear_counter_ = msg_local.hall[i_rr_].data;

    {
      std::lock_guard<std::mutex> lk(mtx_);
      prev_stamp_ = msg_t;
      have_prev_ = true;
    }
    // 不发布，等待下一帧产生有效 Δ
    return;
  }

  //4) 计算 dt（统一用“消息戳”）
  rclcpp::Time prev_stamp_local;
  {
    std::lock_guard<std::mutex> lk(mtx_);
    prev_stamp_local = prev_stamp_;
  }
  const double dt_msg = (msg_t - prev_stamp_local).seconds();
  const double hz = std::max(1e-3, expected_hz_);
  const double T = 1.0 / hz;
  const double ratio = std::clamp(tiny_dt_ratio_, 0.05, 0.9);

  const double tiny_dt = ratio * T;

  // 非法/贴脸 dt 的稳态处理 -
  const rclcpp::Time now = this->now();
  if (dt_msg <= 0.0 || dt_msg < tiny_dt) {
    bad_dt_counter_++;
    const bool time_out =
        have_prev_integ_ && ((now - prev_integ_time_) > hold_time_);
    const bool too_many_bad = (bad_dt_counter_ >= 3);

    if (time_out || too_many_bad) {
      vx_ = 0.0;
      vth_ = 0.0;
      if (have_v_filt_) {
        vx_filt_ = 0.0;
        vth_filt_ = 0.0;
      }
    }
    RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 500,
        "skip frame: dt_msg=%.4f (tiny<=%.4f or non-positive). bad=%d%s",
        dt_msg, tiny_dt, bad_dt_counter_,
        (time_out || too_many_bad) ? " -> vel zeroed" : " -> keep vel briefly");
    return;
  }
  bad_dt_counter_ = 0;
  double dt = dt_msg;
  if (dt > dt_cap_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "Large dt=%.3fs capped to %.2fs", dt, dt_cap_);
    dt = dt_cap_;
  }

  // 计算左右等效位移（内部会更新 former_* 基线）
  left_deltas_average_ = 0.0;
  right_deltas_average_ = 0.0;
  calculateDeltas(msg_local);


  auto ticks_from_m = [&](double meters) -> double {
    return (meters_per_tick_ > 0.0) ? meters / meters_per_tick_ : 0.0;
  };
  const double l_m = left_deltas_average_;
  const double r_m = right_deltas_average_;
  const double l_tik = ticks_from_m(l_m);
  const double r_tik = ticks_from_m(r_m);
  const double dxy = 0.5 * (l_m + r_m);
  if (wheel_track_ <= 1e-9) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                          "wheel_track_ <= 0, skip frame");
    return;
  }

  const double dth = (r_m - l_m) / wheel_track_;
  const double vx_est = (dt > 0.0) ? (dxy / dt) : 0.0;
  const double wz_est = (dt > 0.0) ? (dth / dt) : 0.0;

  const bool ticks_small = (std::abs(l_tik) <= zupt_tick_thresh_ &&
                            std::abs(r_tik) <= zupt_tick_thresh_);
  const bool lin_small = (std::abs(vx_est) < zupt_v_thresh_);
  const bool ang_small = (std::abs(wz_est) < zupt_w_thresh_);
  const bool zupt = ticks_small && lin_small && ang_small;

  // 简单滞回（用成员状态）
  if (zupt) {
    // 进入停状态的平滑收敛
    vx_ = 0.0;
    vth_ = 0.0;
    if (have_v_filt_) {
      const double a_lin = std::exp(-dt / std::max(1e-6, zupt_tau_lin_));
      const double a_ang = std::exp(-dt / std::max(1e-6, zupt_tau_ang_));
      vx_filt_ *= a_lin;
      vth_filt_ *= a_ang;
      if (std::abs(vx_filt_) < filt_zero_lin_)
        vx_filt_ = 0.0;
      if (std::abs(vth_filt_) < filt_zero_ang_)
        vth_filt_ = 0.0;
    }

    prev_integ_time_ = now;
    have_prev_integ_ = true;

    // 接受本帧时间基线（Δ≈0）
    {
      std::lock_guard<std::mutex> lk(mtx_);
      prev_stamp_ = msg_t;
    }
    return;
  }

  vx_ = dxy / dt;
  vth_ = dth / dt;

  if (!have_v_filt_) {
    vx_filt_ = vx_;
    vth_filt_ = vth_;
    have_v_filt_ = true;
  } else {
    vx_filt_ = vel_alpha_ * vx_filt_ + (1.0 - vel_alpha_) * vx_;
    vth_filt_ = vel_alpha_ * vth_filt_ + (1.0 - vel_alpha_) * vth_;
  }

  if (std::abs(dth) < 1e-9) {
    x_ += dxy * std::cos(th_);
    y_ += dxy * std::sin(th_);
  } else {
    const double R = dxy / dth;
    const double sin_th = std::sin(th_);
    const double cos_th = std::cos(th_);
    const double sin_th_d = std::sin(th_ + dth);
    const double cos_th_d = std::cos(th_ + dth);
    x_ += R * (sin_th_d - sin_th);
    y_ += -R * (cos_th_d - cos_th);
  }
  th_ += dth;
  normalizeYaw_(th_);

  prev_integ_time_ = now;
  have_prev_integ_ = true;

  // 成功积分后推进时间基线
  {
    std::lock_guard<std::mutex> lk(mtx_);
    prev_stamp_ = msg_t;
  }

  RCLCPP_DEBUG(this->get_logger(),
               "[ODOM-DBG] dt=%.4f L:%.1f tik(%.4fm) R:%.1f tik(%.4fm) "
               "dxy=%.4fm vx=%.3f",
               dt, l_tik, l_m, r_tik, r_m, dxy, (dt > 0.0 ? dxy / dt : 0.0));
}

void Odometry::middleTwoWheelsMode(
    const dalu_odom_msgs::msg::Praser &msg_local) {
  if (i_l_ < 0 || i_r_ < 0)
    return;

  auto ok_hall = [&](int idx) -> bool {
    return idx >= 0 && static_cast<size_t>(idx) < msg_local.hall.size();
  };
  if (!ok_hall(i_l_) || !ok_hall(i_r_)) {
    RCLCPP_WARN(this->get_logger(),
                "[middle2] hall.size=%zu, 索引(l=%d r=%d) 越界，本帧忽略",
                msg_local.hall.size(), i_l_, i_r_);
    return;
  }

  const uint32_t l_cnt = msg_local.hall[i_l_].data;
  const uint32_t r_cnt = msg_local.hall[i_r_].data;

  auto [d_l, ok_l] = diff_with_filter_(l_cnt, former_left_counter_);
  auto [d_r, ok_r] = diff_with_filter_(r_cnt, former_right_counter_);
  const bool bad = !(ok_l && ok_r);

  if (use_filter_ && bad) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "[middle2] Δtick异常: L(%u→%u,Δ=%d) R(%u→%u,Δ=%d)",
                         (unsigned)former_left_counter_, (unsigned)l_cnt, d_l,
                         (unsigned)former_right_counter_, (unsigned)r_cnt, d_r);
    left_deltas_average_ = 0.0;
    right_deltas_average_ = 0.0;
    return;
  }

  left_deltas_average_ = meters_per_tick_ * d_l;
  right_deltas_average_ = meters_per_tick_ * d_r;

  {
    std::lock_guard<std::mutex> lk(mtx_);
    former_left_counter_ = l_cnt;
    former_right_counter_ = r_cnt;
  }
}

void Odometry::borderFourWheelsMode(
    const dalu_odom_msgs::msg::Praser &msg_local) {
  if (i_lf_ < 0 || i_lr_ < 0 || i_rf_ < 0 || i_rr_ < 0)
    return;

  auto ok_hall = [&](int idx) -> bool {
    return idx >= 0 && static_cast<size_t>(idx) < msg_local.hall.size();
  };
  auto ok_servo = [&](int idx) -> bool {
    return idx >= 0 && static_cast<size_t>(idx) < msg_local.servo_angle.size();
  };
  if (!ok_hall(i_lf_) || !ok_hall(i_lr_) || !ok_hall(i_rf_) ||
      !ok_hall(i_rr_)) {
    RCLCPP_WARN(
        this->get_logger(),
        "[border4] hall.size=%zu 索引(lf=%d lr=%d rf=%d rr=%d) 越界，本帧忽略",
        msg_local.hall.size(), i_lf_, i_lr_, i_rf_, i_rr_);
    return;
  }
  if (!ok_servo(i_lf_) || !ok_servo(i_lr_) || !ok_servo(i_rf_) ||
      !ok_servo(i_rr_)) {
    RCLCPP_WARN(this->get_logger(),
                "[border4] servo_angle.size=%zu 索引(lf=%d lr=%d rf=%d rr=%d) "
                "越界，本帧忽略",
                msg_local.servo_angle.size(), i_lf_, i_lr_, i_rf_, i_rr_);
    return;
  }

  auto get_counter = [&](int idx) { return msg_local.hall[idx].data; };
  auto get_angle = [&](int idx) { return msg_local.servo_angle[idx].data; };

  const uint32_t lf_cnt = get_counter(i_lf_);
  const uint32_t lr_cnt = get_counter(i_lr_);
  const uint32_t rf_cnt = get_counter(i_rf_);
  const uint32_t rr_cnt = get_counter(i_rr_);

  left_front_servo_angle_ = get_angle(i_lf_);
  left_rear_servo_angle_ = get_angle(i_lr_);
  right_front_servo_angle_ = get_angle(i_rf_);
  right_rear_servo_angle_ = get_angle(i_rr_);

  auto [d_lf, ok_lf] = diff_with_filter_(lf_cnt, former_left_front_counter_);
  auto [d_lr, ok_lr] = diff_with_filter_(lr_cnt, former_left_rear_counter_);
  auto [d_rf, ok_rf] = diff_with_filter_(rf_cnt, former_right_front_counter_);
  auto [d_rr, ok_rr] = diff_with_filter_(rr_cnt, former_right_rear_counter_);

  const bool bad = !(ok_lf && ok_lr && ok_rf && ok_rr);
  if (use_filter_ && bad) {
    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "[border4] Δtick异常: lf(%u→%u,Δ=%d) lr(%u→%u,Δ=%d) rf(%u→%u,Δ=%d) "
        "rr(%u→%u,Δ=%d)",
        (unsigned)former_left_front_counter_, (unsigned)lf_cnt, d_lf,
        (unsigned)former_left_rear_counter_, (unsigned)lr_cnt, d_lr,
        (unsigned)former_right_front_counter_, (unsigned)rf_cnt, d_rf,
        (unsigned)former_right_rear_counter_, (unsigned)rr_cnt, d_rr);
    left_deltas_average_ = 0.0;
    right_deltas_average_ = 0.0;
    return;
  }

  const double lf_m = meters_per_tick_ * d_lf;
  const double lr_m = meters_per_tick_ * d_lr;
  const double rf_m = meters_per_tick_ * d_rf;
  const double rr_m = meters_per_tick_ * d_rr;

  auto cos_deg = [](int16_t deg) -> double {
    return (std::abs(deg) < 2) ? 1.0 : std::cos(deg * M_PI / 180.0);
  };
  const double c_lf = cos_deg(left_front_servo_angle_);
  const double c_lr = cos_deg(left_rear_servo_angle_);
  const double c_rf = cos_deg(right_front_servo_angle_);
  const double c_rr = cos_deg(right_rear_servo_angle_);

  left_deltas_average_ = 0.5 * (lf_m * c_lf + lr_m * c_lr);
  right_deltas_average_ = 0.5 * (rf_m * c_rf + rr_m * c_rr);

  {
    std::lock_guard<std::mutex> lk(mtx_);
    former_left_front_counter_ = lf_cnt;
    former_left_rear_counter_ = lr_cnt;
    former_right_front_counter_ = rf_cnt;
    former_right_rear_counter_ = rr_cnt;
  }
}

void Odometry::sixWheelsMode(const dalu_odom_msgs::msg::Praser &msg_local) {
  if (i_lf_ < 0 || i_l_ < 0 || i_lr_ < 0 || i_rf_ < 0 || i_r_ < 0 || i_rr_ < 0)
    return;

  auto ok_hall = [&](int idx) -> bool {
    return idx >= 0 && static_cast<size_t>(idx) < msg_local.hall.size();
  };
  auto ok_servo = [&](int idx) -> bool {
    return idx >= 0 && static_cast<size_t>(idx) < msg_local.servo_angle.size();
  };

  if (!ok_hall(i_lf_) || !ok_hall(i_l_) || !ok_hall(i_lr_) || !ok_hall(i_rf_) ||
      !ok_hall(i_r_) || !ok_hall(i_rr_)) {
    RCLCPP_WARN(this->get_logger(),
                "[six] hall.size=%zu 索引(lf=%d l=%d lr=%d rf=%d r=%d rr=%d) "
                "越界，本帧忽略",
                msg_local.hall.size(), i_lf_, i_l_, i_lr_, i_rf_, i_r_, i_rr_);
    return;
  }
  if (!ok_servo(i_lf_) || !ok_servo(i_l_) || !ok_servo(i_lr_) ||
      !ok_servo(i_rf_) || !ok_servo(i_r_) || !ok_servo(i_rr_)) {
    RCLCPP_WARN(this->get_logger(),
                "[six] servo_angle.size=%zu 索引(lf=%d l=%d lr=%d rf=%d r=%d "
                "rr=%d) 越界，本帧忽略",
                msg_local.servo_angle.size(), i_lf_, i_l_, i_lr_, i_rf_, i_r_,
                i_rr_);
    return;
  }

  const uint32_t lf_cnt = msg_local.hall[i_lf_].data;
  const uint32_t l_cnt = msg_local.hall[i_l_].data;
  const uint32_t lr_cnt = msg_local.hall[i_lr_].data;
  const uint32_t rf_cnt = msg_local.hall[i_rf_].data;
  const uint32_t r_cnt = msg_local.hall[i_r_].data;
  const uint32_t rr_cnt = msg_local.hall[i_rr_].data;

  left_front_servo_angle_ = msg_local.servo_angle[i_lf_].data;
  left_servo_angle_ = msg_local.servo_angle[i_l_].data; // 中轮
  left_rear_servo_angle_ = msg_local.servo_angle[i_lr_].data;
  right_front_servo_angle_ = msg_local.servo_angle[i_rf_].data;
  right_servo_angle_ = msg_local.servo_angle[i_r_].data; // 中轮
  right_rear_servo_angle_ = msg_local.servo_angle[i_rr_].data;

  auto [d_lf, ok_lf] = diff_with_filter_(lf_cnt, former_left_front_counter_);
  auto [d_l, ok_l] = diff_with_filter_(l_cnt, former_left_counter_);
  auto [d_lr, ok_lr] = diff_with_filter_(lr_cnt, former_left_rear_counter_);
  auto [d_rf, ok_rf] = diff_with_filter_(rf_cnt, former_right_front_counter_);
  auto [d_r, ok_r] = diff_with_filter_(r_cnt, former_right_counter_);
  auto [d_rr, ok_rr] = diff_with_filter_(rr_cnt, former_right_rear_counter_);

  const bool bad = !(ok_lf && ok_l && ok_lr && ok_rf && ok_r && ok_rr);
  if (use_filter_ && bad) {
    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "[six] Δtick异常: lf(%u→%u,Δ=%d) l(%u→%u,Δ=%d) lr(%u→%u,Δ=%d) "
        "rf(%u→%u,Δ=%d) r(%u→%u,Δ=%d) rr(%u→%u,Δ=%d)",
        (unsigned)former_left_front_counter_, (unsigned)lf_cnt, d_lf,
        (unsigned)former_left_counter_, (unsigned)l_cnt, d_l,
        (unsigned)former_left_rear_counter_, (unsigned)lr_cnt, d_lr,
        (unsigned)former_right_front_counter_, (unsigned)rf_cnt, d_rf,
        (unsigned)former_right_counter_, (unsigned)r_cnt, d_r,
        (unsigned)former_right_rear_counter_, (unsigned)rr_cnt, d_rr);
    left_deltas_average_ = 0.0;
    right_deltas_average_ = 0.0;
    return;
  }

  const double lf_m = meters_per_tick_ * d_lf;
  const double l_m = meters_per_tick_ * d_l;
  const double lr_m = meters_per_tick_ * d_lr;
  const double rf_m = meters_per_tick_ * d_rf;
  const double r_m = meters_per_tick_ * d_r;
  const double rr_m = meters_per_tick_ * d_rr;

  auto cos_deg = [](int16_t deg) -> double {
    return (std::abs(deg) < 2) ? 1.0 : std::cos(deg * M_PI / 180.0);
  };
  const double c_lf = cos_deg(left_front_servo_angle_);
  const double c_lr = cos_deg(left_rear_servo_angle_);
  const double c_rf = cos_deg(right_front_servo_angle_);
  const double c_rr = cos_deg(right_rear_servo_angle_);

  const double left_proj = 0.5 * (lf_m * c_lf + lr_m * c_lr);
  const double right_proj = 0.5 * (rf_m * c_rf + rr_m * c_rr);
  left_deltas_average_ = 0.5 * (left_proj + l_m); // 中轮视作前向
  right_deltas_average_ = 0.5 * (right_proj + r_m);

  {
    std::lock_guard<std::mutex> lk(mtx_);
    former_left_front_counter_ = lf_cnt;
    former_left_counter_ = l_cnt;
    former_left_rear_counter_ = lr_cnt;
    former_right_front_counter_ = rf_cnt;
    former_right_counter_ = r_cnt;
    former_right_rear_counter_ = rr_cnt;
  }
}

void Odometry::calculateDeltas(const dalu_odom_msgs::msg::Praser &msg_local) {
  switch (odom_type_) {
  case SIX_WHEEL_MODE:
    sixWheelsMode(msg_local);
    break;
  case BORDER_FOUR_WHEEL_MODE:
    borderFourWheelsMode(msg_local);
    break;
  case MIDDLE_TWO_WHEELS_MODE:
    middleTwoWheelsMode(msg_local);
    break;
  default:
    break;
  }
  // 处理编码器正反
  if (reverse_encoder_) {
    left_deltas_average_ = -left_deltas_average_;
    right_deltas_average_ = -right_deltas_average_;
  }
}

void Odometry::publishOdomAndTF_(const rclcpp::Time &stamp) {
  // 姿态
  tf2::Quaternion q;
  q.setRPY(0, 0, th_);
  if (have_last_q_) {
    const double dot = q.w() * last_q_.w() + q.x() * last_q_.x() +
                       q.y() * last_q_.y() + q.z() * last_q_.z();
    if (dot < 0.0)
      q = tf2::Quaternion(-q.x(), -q.y(), -q.z(), -q.w());
  }
  last_q_ = q;
  have_last_q_ = true;

  geometry_msgs::msg::Quaternion odom_quat = tf2::toMsg(q);

  nav_msgs::msg::Odometry odom;
  odom.header.stamp = stamp;
  odom.header.frame_id = odom_frame_;
  odom.child_frame_id = base_frame_;
  auto deadband = [](double v, double th) {
    return (std::abs(v) < th) ? 0.0 : v;
  };
  double vx_pub = have_v_filt_ ? vx_filt_ : vx_;
  double wz_pub = have_v_filt_ ? vth_filt_ : vth_;
  vx_pub = deadband(vx_pub, 1e-3); // 线速度死区
  wz_pub = deadband(wz_pub, 1e-4); // 角速度死区

  odom.twist.twist.linear.x = vx_pub;
  odom.twist.twist.angular.z = wz_pub;
  odom.twist.twist.linear.y = 0.0;
  odom.twist.twist.linear.z = 0.0;
  odom.twist.twist.angular.x = 0.0;
  odom.twist.twist.angular.y = 0.0;

  odom.pose.pose.position.x = x_;
  odom.pose.pose.position.y = y_;
  odom.pose.pose.position.z = 0.0;
  odom.pose.pose.orientation = odom_quat;

  odom.pose.covariance[0] = .1;
  odom.pose.covariance[7] = .1;
  odom.pose.covariance[14] = .1;
  odom.pose.covariance[21] = 5e-2;
  odom.pose.covariance[28] = 5e-2;
  odom.pose.covariance[35] = 5e-2;
  odom.twist.covariance[0] = 0.10;
  odom.twist.covariance[7] = 2.5e-3;
  odom.twist.covariance[14] = 1e3;
  odom.twist.covariance[21] = 1e3;
  odom.twist.covariance[28] = 1e3;
  odom.twist.covariance[35] = 0.04;

  if (pub_tf_) {
    geometry_msgs::msg::TransformStamped tfm;
    tfm.header.stamp = stamp;
    tfm.header.frame_id = odom_frame_;
    tfm.child_frame_id = base_frame_;
    tfm.transform.translation.x = x_;
    tfm.transform.translation.y = y_;
    tfm.transform.translation.z = 0.0;
    tfm.transform.rotation = odom_quat;
    broadcaster_->sendTransform(tfm);
  }

  odom_pub_->publish(odom);
}