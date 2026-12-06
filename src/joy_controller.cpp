// joy_controller: membaca joystick Xbox (sensor_msgs/Joy) dan mengirim perintah
// gerak AUV/ROV ke /cmd_vel (geometry_msgs/Twist).
//
// Pemetaan ke Twist (konvensi ROS REP-103: x maju, y kiri, z atas):
//   linear.x  = surge  (maju +)
//   linear.y  = sway   (kiri +)
//   linear.z  = depth  (naik +, turun -)
//   angular.z = yaw    (CCW / putar kiri +)
//   angular.y = pitch  (D-pad atas/bawah)
//   angular.x = roll   (D-pad kiri/kanan)
//
// Perintah tambahan:
//   /armed         (std_msgs/Bool)   status arming   - START arm, BACK disarm
//   /control_mode  (std_msgs/String) mode kendali    - A: MANUAL, X: STABILIZE, Y: DEPTH_HOLD
//   LB / RB        menurunkan / menaikkan speed gain

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

class JoyController : public rclcpp::Node
{
public:
  JoyController()
  : Node("joy_controller")
  {
    // --- Parameter umum ---
    const auto cmd_vel_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    const double publish_rate = std::max(1.0, declare_parameter<double>("publish_rate", 20.0));
    joy_timeout_ = declare_parameter<double>("joy_timeout", 0.5);
    disarm_on_timeout_ = declare_parameter<bool>("disarm_on_timeout", true);
    require_neutral_to_arm_ = declare_parameter<bool>("require_neutral_to_arm", true);
    deadzone_ = std::clamp(declare_parameter<double>("deadzone", 0.10), 0.0, 0.95);

    // --- Skala keluaran ---
    scale_x_ = declare_parameter<double>("scale_x", 1.0);
    scale_y_ = declare_parameter<double>("scale_y", 1.0);
    scale_depth_ = declare_parameter<double>("scale_depth", 1.0);
    scale_yaw_ = declare_parameter<double>("scale_yaw", 1.0);
    scale_pitch_ = declare_parameter<double>("scale_pitch", 1.0);
    scale_roll_ = declare_parameter<double>("scale_roll", 1.0);
    invert_depth_ = declare_parameter<bool>("invert_depth", false);

    // --- Pemetaan axes (layout game_controller_node) ---
    axis_x_ = declare_parameter<int>("axis_x", 1);
    axis_y_ = declare_parameter<int>("axis_y", 0);
    axis_depth_ = declare_parameter<int>("axis_depth", 3);
    axis_yaw_ = declare_parameter<int>("axis_yaw", 2);

    // --- Pemetaan tombol ---
    btn_arm_ = declare_parameter<int>("button_arm", 6);
    btn_disarm_ = declare_parameter<int>("button_disarm", 4);
    btn_manual_ = declare_parameter<int>("button_mode_manual", 0);
    btn_stabilize_ = declare_parameter<int>("button_mode_stabilize", 2);
    btn_depth_hold_ = declare_parameter<int>("button_mode_depth_hold", 3);
    btn_gain_down_ = declare_parameter<int>("button_gain_down", 9);
    btn_gain_up_ = declare_parameter<int>("button_gain_up", 10);
    btn_pitch_up_ = declare_parameter<int>("button_pitch_up", 11);
    btn_pitch_down_ = declare_parameter<int>("button_pitch_down", 12);
    btn_roll_left_ = declare_parameter<int>("button_roll_left", 13);
    btn_roll_right_ = declare_parameter<int>("button_roll_right", 14);

    // --- Speed gain ---
    gain_min_ = declare_parameter<double>("gain_min", 0.1);
    gain_max_ = declare_parameter<double>("gain_max", 1.0);
    gain_step_ = declare_parameter<double>("gain_step", 0.1);
    gain_ = std::clamp(declare_parameter<double>("gain_initial", 0.5), gain_min_, gain_max_);

    // --- Publisher / subscriber ---
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);

    // Status arming & mode dikirim "latched" agar subscriber baru langsung dapat nilai terakhir.
    const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
    armed_pub_ = create_publisher<std_msgs::msg::Bool>("armed", latched_qos);
    mode_pub_ = create_publisher<std_msgs::msg::String>("control_mode", latched_qos);

    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
      "joy", 10, std::bind(&JoyController::joyCallback, this, std::placeholders::_1));

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate),
      std::bind(&JoyController::publishCommand, this));

    last_joy_time_ = now();
    publishArmed();
    publishMode();

    RCLCPP_INFO(
      get_logger(), "joy_controller siap -> %s | DISARMED | mode %s | gain %.1f",
      cmd_vel_topic.c_str(), mode_.c_str(), gain_);
  }

private:
  using Buttons = std::vector<int32_t>;

  // ---------- Helper ----------
  static double axisAt(const sensor_msgs::msg::Joy & msg, int idx)
  {
    if (idx < 0 || static_cast<std::size_t>(idx) >= msg.axes.size()) {
      return 0.0;
    }
    return static_cast<double>(msg.axes[static_cast<std::size_t>(idx)]);
  }

  static int held(const Buttons & buttons, int idx)
  {
    if (idx < 0 || static_cast<std::size_t>(idx) >= buttons.size()) {
      return 0;
    }
    return buttons[static_cast<std::size_t>(idx)] != 0 ? 1 : 0;
  }

  // Deadzone dengan rescale agar keluaran tetap mulus dari 0 sampai 1.
  double shape(double v) const
  {
    const double mag = std::abs(v);
    if (mag <= deadzone_) {
      return 0.0;
    }
    const double scaled = (mag - deadzone_) / (1.0 - deadzone_);
    return std::copysign(std::min(scaled, 1.0), v);
  }

  bool sticksNeutral() const
  {
    constexpr double eps = 1e-9;
    return std::abs(cmd_.linear.x) < eps && std::abs(cmd_.linear.y) < eps &&
           std::abs(cmd_.linear.z) < eps && std::abs(cmd_.angular.z) < eps;
  }

  // ---------- Callback joystick ----------
  void joyCallback(const sensor_msgs::msg::Joy::SharedPtr msg)
  {
    last_joy_time_ = now();
    have_joy_ = true;
    timed_out_ = false;

    // 1) Gerakan utama dari stick
    const double depth_sign = invert_depth_ ? -1.0 : 1.0;
    cmd_.linear.x = shape(axisAt(*msg, axis_x_)) * scale_x_ * gain_;
    cmd_.linear.y = shape(axisAt(*msg, axis_y_)) * scale_y_ * gain_;
    cmd_.linear.z = shape(axisAt(*msg, axis_depth_)) * scale_depth_ * gain_ * depth_sign;
    cmd_.angular.z = shape(axisAt(*msg, axis_yaw_)) * scale_yaw_ * gain_;

    // 2) Pitch & roll dari D-pad
    cmd_.angular.y =
      (held(msg->buttons, btn_pitch_up_) - held(msg->buttons, btn_pitch_down_)) * scale_pitch_ * gain_;
    cmd_.angular.x =
      (held(msg->buttons, btn_roll_right_) - held(msg->buttons, btn_roll_left_)) * scale_roll_ * gain_;

    // 3) Tombol (deteksi tepi: hanya saat baru ditekan)
    const auto rising = [&](int idx) {
        return held(msg->buttons, idx) == 1 && held(prev_buttons_, idx) == 0;
      };

    if (rising(btn_arm_) && !armed_) {
      if (require_neutral_to_arm_ && !sticksNeutral()) {
        RCLCPP_WARN(get_logger(), "Arming ditolak: kembalikan semua stick ke netral dulu.");
      } else {
        setArmed(true);
      }
    }
    if (rising(btn_disarm_)) {
      setArmed(false);
    }

    if (rising(btn_manual_)) {
      setMode("MANUAL");
    }
    if (rising(btn_stabilize_)) {
      setMode("STABILIZE");
    }
    if (rising(btn_depth_hold_)) {
      setMode("DEPTH_HOLD");
    }

    if (rising(btn_gain_up_)) {
      adjustGain(+gain_step_);
    }
    if (rising(btn_gain_down_)) {
      adjustGain(-gain_step_);
    }

    prev_buttons_ = msg->buttons;
  }

  // ---------- Timer: kirim /cmd_vel secara periodik ----------
  void publishCommand()
  {
    geometry_msgs::msg::Twist out;  // semua nol

    if (have_joy_ && (now() - last_joy_time_).seconds() > joy_timeout_) {
      // Joystick berhenti mengirim data -> keluaran nol demi keselamatan.
      if (!timed_out_) {
        timed_out_ = true;
        RCLCPP_WARN(get_logger(), "Tidak ada data /joy > %.2f s, output di-nol-kan.", joy_timeout_);
        if (armed_ && disarm_on_timeout_) {
          setArmed(false);
        }
      }
    } else if (armed_ && have_joy_) {
      out = cmd_;
    }

    cmd_pub_->publish(out);
  }

  // ---------- Status ----------
  void setArmed(bool armed)
  {
    if (armed_ == armed) {
      return;
    }
    armed_ = armed;
    if (!armed_) {
      cmd_ = geometry_msgs::msg::Twist();
    }
    publishArmed();
    RCLCPP_INFO(get_logger(), "%s", armed_ ? "ARMED" : "DISARMED");
  }

  void setMode(const std::string & mode)
  {
    if (mode_ == mode) {
      return;
    }
    mode_ = mode;
    publishMode();
    RCLCPP_INFO(get_logger(), "Mode kendali: %s", mode_.c_str());
  }

  void adjustGain(double delta)
  {
    gain_ = std::clamp(gain_ + delta, gain_min_, gain_max_);
    RCLCPP_INFO(get_logger(), "Speed gain: %.1f", gain_);
  }

  void publishArmed()
  {
    std_msgs::msg::Bool msg;
    msg.data = armed_;
    armed_pub_->publish(msg);
  }

  void publishMode()
  {
    std_msgs::msg::String msg;
    msg.data = mode_;
    mode_pub_->publish(msg);
  }

  // ---------- Anggota ----------
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr armed_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  geometry_msgs::msg::Twist cmd_;
  Buttons prev_buttons_;
  rclcpp::Time last_joy_time_;

  bool armed_{false};
  bool have_joy_{false};
  bool timed_out_{false};
  std::string mode_{"MANUAL"};

  double joy_timeout_{0.5};
  bool disarm_on_timeout_{true};
  bool require_neutral_to_arm_{true};
  double deadzone_{0.10};
  double scale_x_{1.0}, scale_y_{1.0}, scale_depth_{1.0};
  double scale_yaw_{1.0}, scale_pitch_{1.0}, scale_roll_{1.0};
  bool invert_depth_{false};
  double gain_{0.5}, gain_min_{0.1}, gain_max_{1.0}, gain_step_{0.1};

  int axis_x_{1}, axis_y_{0}, axis_depth_{3}, axis_yaw_{2};
  int btn_arm_{6}, btn_disarm_{4};
  int btn_manual_{0}, btn_stabilize_{2}, btn_depth_hold_{3};
  int btn_gain_down_{9}, btn_gain_up_{10};
  int btn_pitch_up_{11}, btn_pitch_down_{12}, btn_roll_left_{13}, btn_roll_right_{14};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<JoyController>());
  rclcpp::shutdown();
  return 0;
}
