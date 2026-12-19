#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "mavros_msgs/msg/override_rc_in.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/set_mode.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

class MavlinkBridge : public rclcpp::Node
{
public:
  MavlinkBridge()
  : Node("mavlink_bridge_node")
  {
    // --- Mode & topic/service ---
    input_mode_ = declare_parameter<std::string>("input_mode", "auto");
    const auto cmd_vel_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    const auto armed_topic = declare_parameter<std::string>("armed_topic", "/armed");
    const auto mode_topic = declare_parameter<std::string>("control_mode_topic", "/control_mode");
    const auto joy_topic = declare_parameter<std::string>("joy_topic", "/joy");
    const auto rc_topic = declare_parameter<std::string>("rc_override_topic", "/mavros/rc/override");
    const auto state_topic = declare_parameter<std::string>("mavros_state_topic", "/mavros/state");
    const auto arming_srv = declare_parameter<std::string>("arming_service", "/mavros/cmd/arming");
    const auto set_mode_srv = declare_parameter<std::string>("set_mode_service", "/mavros/set_mode");

    const double publish_rate = std::max(1.0, declare_parameter<double>("publish_rate", 20.0));
    cmd_timeout_ = std::max(0.05, declare_parameter<double>("cmd_timeout", 0.5));

    // --- Rentang PWM ArduSub ---
    pwm_min_ = static_cast<int>(declare_parameter<int>("pwm_min", 1100));
    pwm_neutral_ = static_cast<int>(declare_parameter<int>("pwm_neutral", 1500));
    pwm_max_ = static_cast<int>(declare_parameter<int>("pwm_max", 1900));

    // --- Skala & arah tiap sumbu gerak (konvensi input ROS REP-103 -> ArduSub RC) ---
    scale_forward_ = declare_parameter<double>("scale_forward", 1.0);
    scale_lateral_ = declare_parameter<double>("scale_lateral", 1.0);
    scale_vertical_ = declare_parameter<double>("scale_vertical", 1.0);
    scale_yaw_ = declare_parameter<double>("scale_yaw", 1.0);
    scale_pitch_ = declare_parameter<double>("scale_pitch", 1.0);
    scale_roll_ = declare_parameter<double>("scale_roll", 1.0);

    invert_forward_ = declare_parameter<bool>("invert_forward", false);
    invert_lateral_ = declare_parameter<bool>("invert_lateral", true);   // REP-103 +kiri -> CH6 +kanan
    invert_vertical_ = declare_parameter<bool>("invert_vertical", false);
    invert_yaw_ = declare_parameter<bool>("invert_yaw", true);           // REP-103 +CCW -> CH4 +CW
    invert_pitch_ = declare_parameter<bool>("invert_pitch", false);
    invert_roll_ = declare_parameter<bool>("invert_roll", false);

    // --- Fallback pemetaan /joy langsung (layout game_controller_node / joy_controller.yaml) ---
    deadzone_ = std::clamp(declare_parameter<double>("deadzone", 0.10), 0.0, 0.95);
    gain_min_ = declare_parameter<double>("gain_min", 0.1);
    gain_max_ = declare_parameter<double>("gain_max", 1.0);
    gain_step_ = declare_parameter<double>("gain_step", 0.1);
    gain_ = std::clamp(declare_parameter<double>("gain_initial", 0.5), gain_min_, gain_max_);
    require_neutral_to_arm_ = declare_parameter<bool>("require_neutral_to_arm", true);
    disarm_on_timeout_ = declare_parameter<bool>("disarm_on_timeout", true);
    release_rc_when_disarmed_ = declare_parameter<bool>("release_rc_when_disarmed", true);

    axis_forward_ = declare_parameter<int>("axis_forward", 1);
    axis_lateral_ = declare_parameter<int>("axis_lateral", 0);
    axis_vertical_ = declare_parameter<int>("axis_vertical", 3);
    axis_yaw_ = declare_parameter<int>("axis_yaw", 2);

    btn_arm_toggle_ = declare_parameter<int>("button_arm_toggle", 6);
    btn_lights_toggle_ = declare_parameter<int>("button_lights_toggle", 4);
    btn_manual_ = declare_parameter<int>("button_mode_manual", 0);
    btn_stabilize_ = declare_parameter<int>("button_mode_stabilize", 2);
    btn_depth_hold_ = declare_parameter<int>("button_mode_depth_hold", 3);
    btn_gain_down_ = declare_parameter<int>("button_gain_down", 9);
    btn_gain_up_ = declare_parameter<int>("button_gain_up", 10);
    btn_roll_left_ = declare_parameter<int>("button_roll_left", 13);
    btn_roll_right_ = declare_parameter<int>("button_roll_right", 14);

    // --- Publisher / Subscriber / Service Client ---
    rc_pub_ = create_publisher<mavros_msgs::msg::OverrideRCIn>(rc_topic, 10);

    const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic, 10, std::bind(&MavlinkBridge::onCmdVel, this, std::placeholders::_1));
    armed_sub_ = create_subscription<std_msgs::msg::Bool>(
      armed_topic, latched_qos, std::bind(&MavlinkBridge::onArmed, this, std::placeholders::_1));
    mode_sub_ = create_subscription<std_msgs::msg::String>(
      mode_topic, latched_qos, std::bind(&MavlinkBridge::onControlMode, this, std::placeholders::_1));
    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
      joy_topic, 10, std::bind(&MavlinkBridge::onJoy, this, std::placeholders::_1));
    state_sub_ = create_subscription<mavros_msgs::msg::State>(
      state_topic, 10, std::bind(&MavlinkBridge::onMavrosState, this, std::placeholders::_1));

    arming_client_ = create_client<mavros_msgs::srv::CommandBool>(arming_srv);
    set_mode_client_ = create_client<mavros_msgs::srv::SetMode>(set_mode_srv);

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate),
      std::bind(&MavlinkBridge::onTimer, this));

    RCLCPP_INFO(
      get_logger(),
      "mavlink_bridge_node aktif | input_mode=%s | cmd_vel=%s | rc_override=%s",
      input_mode_.c_str(), cmd_vel_topic.c_str(), rc_topic.c_str());
  }

private:
  // ---------- Utilitas ----------
  static double axisAt(const sensor_msgs::msg::Joy & msg, int idx)
  {
    if (idx < 0 || static_cast<std::size_t>(idx) >= msg.axes.size()) {
      return 0.0;
    }
    const double val = static_cast<double>(msg.axes[static_cast<std::size_t>(idx)]);
    return std::isfinite(val) ? std::clamp(val, -1.0, 1.0) : 0.0;
  }

  static int held(const std::vector<int32_t> & buttons, int idx)
  {
    if (idx < 0 || static_cast<std::size_t>(idx) >= buttons.size()) {
      return 0;
    }
    return buttons[static_cast<std::size_t>(idx)] != 0 ? 1 : 0;
  }

  double shape(double v) const
  {
    const double mag = std::abs(v);
    if (mag <= deadzone_) {
      return 0.0;
    }
    const double scaled = (mag - deadzone_) / (1.0 - deadzone_);
    return std::copysign(std::min(scaled, 1.0), v);
  }

  uint16_t toPwm(double val, double scale, bool invert) const
  {
    if (!std::isfinite(val)) {
      return static_cast<uint16_t>(pwm_neutral_);
    }
    const double sign = invert ? -1.0 : 1.0;
    const double norm = std::clamp(val * scale * sign, -1.0, 1.0);
    const double half_span = static_cast<double>(
      norm >= 0.0 ? (pwm_max_ - pwm_neutral_) : (pwm_neutral_ - pwm_min_));
    const double pwm = static_cast<double>(pwm_neutral_) + (half_span * norm);
    return static_cast<uint16_t>(
      std::lround(std::clamp(pwm, static_cast<double>(pwm_min_), static_cast<double>(pwm_max_))));
  }

  static std::string mapModeToArduSub(const std::string & mode)
  {
    // joy_controller mengirim "DEPTH_HOLD", sedangkan MAVROS ArduSub menggunakan "ALT_HOLD".
    if (mode == "DEPTH_HOLD") {
      return "ALT_HOLD";
    }
    return mode;
  }

  bool usingCmdVel() const
  {
    if (input_mode_ == "cmd_vel") {
      return true;
    }
    if (input_mode_ == "joy") {
      return false;
    }
    return have_cmd_vel_ || cmd_vel_sub_->get_publisher_count() > 0;
  }

  mavros_msgs::msg::OverrideRCIn twistToRcOverride(const geometry_msgs::msg::Twist & twist) const
  {
    mavros_msgs::msg::OverrideRCIn msg;
    msg.channels.fill(mavros_msgs::msg::OverrideRCIn::CHAN_RELEASE);

    msg.channels[0] = toPwm(twist.angular.y, scale_pitch_, invert_pitch_);     // CH1: Pitch
    msg.channels[1] = toPwm(twist.angular.x, scale_roll_, invert_roll_);       // CH2: Roll
    msg.channels[2] = toPwm(twist.linear.z, scale_vertical_, invert_vertical_); // CH3: Throttle / Vertical
    msg.channels[3] = toPwm(twist.angular.z, scale_yaw_, invert_yaw_);         // CH4: Yaw
    msg.channels[4] = toPwm(twist.linear.x, scale_forward_, invert_forward_);  // CH5: Forward / Surge
    msg.channels[5] = toPwm(twist.linear.y, scale_lateral_, invert_lateral_);  // CH6: Lateral / Sway
    return msg;
  }

  static mavros_msgs::msg::OverrideRCIn makeReleaseMsg()
  {
    mavros_msgs::msg::OverrideRCIn msg;
    msg.channels.fill(mavros_msgs::msg::OverrideRCIn::CHAN_RELEASE);
    return msg;
  }

  // ---------- Callback topic ----------
  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (input_mode_ == "joy") {
      return;
    }
    last_cmd_vel_ = *msg;
    last_cmd_vel_time_ = now();
    have_cmd_vel_ = true;
    cmd_timed_out_ = false;
  }

  void onArmed(const std_msgs::msg::Bool::SharedPtr msg)
  {
    if (input_mode_ == "joy") {
      return;
    }
    requestArmed(msg->data);
  }

  void onControlMode(const std_msgs::msg::String::SharedPtr msg)
  {
    if (input_mode_ == "joy") {
      return;
    }
    requestMode(msg->data);
  }

  void onJoy(const sensor_msgs::msg::Joy::SharedPtr msg)
  {
    if (usingCmdVel()) {
      return;
    }

    last_joy_time_ = now();
    have_joy_ = true;
    joy_timed_out_ = false;

    const auto rising = [&](int idx) {
        return held(msg->buttons, idx) == 1 && held(prev_buttons_, idx) == 0;
      };

    if (rising(btn_gain_up_)) {
      gain_ = std::clamp(gain_ + gain_step_, gain_min_, gain_max_);
      RCLCPP_INFO(get_logger(), "Speed gain (fallback /joy): %.1f", gain_);
    }
    if (rising(btn_gain_down_)) {
      gain_ = std::clamp(gain_ - gain_step_, gain_min_, gain_max_);
      RCLCPP_INFO(get_logger(), "Speed gain (fallback /joy): %.1f", gain_);
    }

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = shape(axisAt(*msg, axis_forward_)) * gain_;
    cmd.linear.y = shape(axisAt(*msg, axis_lateral_)) * gain_;
    cmd.linear.z = shape(axisAt(*msg, axis_vertical_)) * gain_;
    cmd.angular.z = shape(axisAt(*msg, axis_yaw_)) * gain_;
    cmd.angular.y = 0.0;  // D-pad atas/bawah dialihkan ke mekanisme lengan manipulator
    cmd.angular.x = static_cast<double>(
      held(msg->buttons, btn_roll_right_) - held(msg->buttons, btn_roll_left_)) * gain_;

    constexpr double eps = 1e-9;
    const bool sticks_neutral =
      std::abs(cmd.linear.x) < eps && std::abs(cmd.linear.y) < eps &&
      std::abs(cmd.linear.z) < eps && std::abs(cmd.angular.z) < eps;

    // START: 1 tombol toggle ARMED <-> DISARMED
    if (rising(btn_arm_toggle_)) {
      if (desired_armed_) {
        requestArmed(false);
      } else {
        if (require_neutral_to_arm_ && !sticks_neutral) {
          RCLCPP_WARN(get_logger(), "Arming ditolak: kembalikan semua stick ke netral dulu.");
        } else {
          requestArmed(true);
        }
      }
    }

    if (rising(btn_manual_)) {
      requestMode("MANUAL");
    }
    if (rising(btn_stabilize_)) {
      requestMode("STABILIZE");
    }
    if (rising(btn_depth_hold_)) {
      requestMode("DEPTH_HOLD");
    }

    prev_buttons_ = msg->buttons;
    last_joy_cmd_ = cmd;
  }

  void onMavrosState(const mavros_msgs::msg::State::SharedPtr msg)
  {
    const bool was_connected = fcu_connected_;
    fcu_connected_ = msg->connected;
    fcu_armed_ = msg->armed;
    fcu_mode_ = msg->mode;

    if (!was_connected && fcu_connected_) {
      RCLCPP_INFO(
        get_logger(), "Terhubung ke MAVROS FCU (mode=%s, armed=%s)",
        fcu_mode_.c_str(), fcu_armed_ ? "true" : "false");
      if (have_mode_ && fcu_mode_ != desired_mode_) {
        pending_mode_sync_ = true;
      }
      if (have_armed_ && desired_armed_ && !fcu_armed_) {
        pending_arm_sync_ = true;
      }
    }
  }

  // ---------- Permintaan Arming & Mode ke MAVROS ----------
  void requestArmed(bool armed)
  {
    const bool changed = !have_armed_ || (desired_armed_ != armed);
    desired_armed_ = armed;
    have_armed_ = true;

    if (changed) {
      pending_arm_sync_ = true;
      RCLCPP_INFO(get_logger(), "Status ARM diminta: %s", desired_armed_ ? "ARMED" : "DISARMED");
      if (!desired_armed_) {
        rc_pub_->publish(makeReleaseMsg());
      }
    }
    syncMavros();
  }

  void requestMode(const std::string & mode)
  {
    const std::string mapped = mapModeToArduSub(mode);
    const bool changed = !have_mode_ || (desired_mode_ != mapped);
    desired_mode_ = mapped;
    have_mode_ = true;

    if (changed) {
      pending_mode_sync_ = true;
      RCLCPP_INFO(
        get_logger(), "Mode kendali diminta: %s (MAVROS: %s)",
        mode.c_str(), desired_mode_.c_str());
    }
    syncMavros();
  }

  void syncMavros()
  {
    if (!fcu_connected_) {
      return;
    }

    if (pending_mode_sync_ && !mode_in_flight_) {
      if (fcu_mode_ == desired_mode_) {
        pending_mode_sync_ = false;
      } else if (set_mode_client_->service_is_ready()) {
        auto req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
        req->base_mode = 0;
        req->custom_mode = desired_mode_;
        mode_in_flight_ = true;
        pending_mode_sync_ = false;
        const std::string target_mode = desired_mode_;
        set_mode_client_->async_send_request(
          req,
          [this, target_mode](rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future) {
            mode_in_flight_ = false;
            const auto res = future.get();
            if (res->mode_sent) {
              RCLCPP_INFO(get_logger(), "SetMode %s berhasil dikirim.", target_mode.c_str());
            } else {
              RCLCPP_WARN(get_logger(), "SetMode %s ditolak FCU.", target_mode.c_str());
            }
          });
      }
    }

    if (pending_arm_sync_ && !arm_in_flight_) {
      if (fcu_armed_ == desired_armed_) {
        pending_arm_sync_ = false;
      } else if (arming_client_->service_is_ready()) {
        auto req = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
        req->value = desired_armed_;
        arm_in_flight_ = true;
        pending_arm_sync_ = false;
        const bool target_armed = desired_armed_;
        arming_client_->async_send_request(
          req,
          [this, target_armed](rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedFuture future) {
            arm_in_flight_ = false;
            const auto res = future.get();
            if (res->success) {
              RCLCPP_INFO(
                get_logger(), "FCU %s berhasil.", target_armed ? "ARMED" : "DISARMED");
            } else {
              RCLCPP_WARN(
                get_logger(), "FCU %s gagal (result=%u).",
                target_armed ? "ARM" : "DISARM", res->result);
            }
          });
      }
    }
  }

  // ---------- Loop Periodik (20 Hz) ----------
  void onTimer()
  {
    syncMavros();

    const bool cmd_vel_mode = usingCmdVel();
    bool input_ready = false;
    bool timed_out = false;
    geometry_msgs::msg::Twist active_cmd;

    if (cmd_vel_mode) {
      if (have_cmd_vel_) {
        if ((now() - last_cmd_vel_time_).seconds() > cmd_timeout_) {
          timed_out = true;
          if (!cmd_timed_out_) {
            cmd_timed_out_ = true;
            RCLCPP_WARN(
              get_logger(), "Tidak ada pesan /cmd_vel > %.2f s, RC Override dilepaskan.",
              cmd_timeout_);
          }
        } else {
          input_ready = true;
          active_cmd = last_cmd_vel_;
        }
      }
    } else if (have_joy_) {
      if ((now() - last_joy_time_).seconds() > cmd_timeout_) {
        timed_out = true;
        if (!joy_timed_out_) {
          joy_timed_out_ = true;
          RCLCPP_WARN(
            get_logger(), "Tidak ada pesan /joy > %.2f s, RC Override dilepaskan.",
            cmd_timeout_);
          if (desired_armed_ && disarm_on_timeout_) {
            requestArmed(false);
          }
        }
      } else {
        input_ready = true;
        active_cmd = last_joy_cmd_;
      }
    }

    if (!input_ready || timed_out) {
      if (have_cmd_vel_ || have_joy_) {
        rc_pub_->publish(makeReleaseMsg());
      }
      return;
    }

    const bool effective_armed = fcu_connected_ ? fcu_armed_ : desired_armed_;
    if (release_rc_when_disarmed_ && !effective_armed) {
      rc_pub_->publish(makeReleaseMsg());
      return;
    }

    rc_pub_->publish(twistToRcOverride(active_cmd));
  }

  // ---------- Anggota ----------
  rclcpp::Publisher<mavros_msgs::msg::OverrideRCIn>::SharedPtr rc_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr armed_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arming_client_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr set_mode_client_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string input_mode_{"auto"};
  double cmd_timeout_{0.5};
  int pwm_min_{1100}, pwm_neutral_{1500}, pwm_max_{1900};

  double scale_forward_{1.0}, scale_lateral_{1.0}, scale_vertical_{1.0};
  double scale_yaw_{1.0}, scale_pitch_{1.0}, scale_roll_{1.0};
  bool invert_forward_{false}, invert_lateral_{true}, invert_vertical_{false};
  bool invert_yaw_{true}, invert_pitch_{false}, invert_roll_{false};

  double deadzone_{0.10};
  double gain_{0.5}, gain_min_{0.1}, gain_max_{1.0}, gain_step_{0.1};
  bool require_neutral_to_arm_{true};
  bool disarm_on_timeout_{true};
  bool release_rc_when_disarmed_{true};

  int axis_forward_{1}, axis_lateral_{0}, axis_vertical_{3}, axis_yaw_{2};
  int btn_arm_toggle_{6}, btn_lights_toggle_{4};
  int btn_manual_{0}, btn_stabilize_{2}, btn_depth_hold_{3};
  int btn_gain_down_{9}, btn_gain_up_{10};
  int btn_roll_left_{13}, btn_roll_right_{14};

  geometry_msgs::msg::Twist last_cmd_vel_{};
  geometry_msgs::msg::Twist last_joy_cmd_{};
  std::vector<int32_t> prev_buttons_{};
  rclcpp::Time last_cmd_vel_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_joy_time_{0, 0, RCL_ROS_TIME};

  bool have_cmd_vel_{false};
  bool cmd_timed_out_{false};
  bool have_joy_{false};
  bool joy_timed_out_{false};

  bool have_armed_{false};
  bool desired_armed_{false};
  bool pending_arm_sync_{false};
  bool arm_in_flight_{false};

  bool have_mode_{false};
  std::string desired_mode_{"MANUAL"};
  bool pending_mode_sync_{false};
  bool mode_in_flight_{false};

  bool fcu_connected_{false};
  bool fcu_armed_{false};
  std::string fcu_mode_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MavlinkBridge>());
  rclcpp::shutdown();
  return 0;
}
