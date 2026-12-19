// joy_controller: membaca joystick PS3 (sensor_msgs/Joy via game_controller_node) dan
// mengirim perintah gerak AUV/ROV ke /cmd_vel (geometry_msgs/Twist), kendali lengan
// manipulator, buka/tutup gripper (R2), serta toggle lampu depan ROV.
//
// Pemetaan ke Twist (konvensi ROS REP-103: x maju, y kiri, z atas):
//   linear.x  = surge  (maju +)
//   linear.y  = sway   (kiri +)
//   linear.z  = depth  (naik +, turun -)
//   angular.z = yaw    (CCW / putar kiri +)
//   angular.x = roll   (D-pad kiri/kanan)
//   angular.y = 0.0    (D-pad atas/bawah dialihkan ke mekanisme lengan)
//
// Perintah tambahan:
//   /armed                          (std_msgs/Bool)    START (1 tombol toggle ARMED <-> DISARMED)
//   /model/vaquita/lights_cmd       (std_msgs/Bool)    SELECT (toggle kedua lampu depan ON/OFF)
//   /model/vaquita/arm_joint_1_cmd  (std_msgs/Float64) D-pad atas: panjangkan lengan
//   /model/vaquita/arm_joint_2_cmd  (std_msgs/Float64) D-pad bawah: lipat lengan
//   /model/vaquita/servo_cmd        (std_msgs/Float64) Kompensasi otomatis q3 = -(q1 + q2) agar grip tetap lurus ke depan
//   /arm_extension                  (std_msgs/Float64) Status bukaan lengan [0.0=terlipat, 1.0=memanjang]
//   /model/vaquita/gripper_left_cmd (std_msgs/Float64) Trigger R2: toggle buka <-> tutup capit kiri
//   /model/vaquita/gripper_right_cmd(std_msgs/Float64) Trigger R2: toggle buka <-> tutup capit kanan
//   /model/vaquita/suction_attach   (std_msgs/Empty)   Aktifkan cengkeraman objek saat gripper ditutup
//   /model/vaquita/suction_detach   (std_msgs/Empty)   Lepaskan objek saat gripper dibuka
//   /gripper_open                   (std_msgs/Bool)    Status gripper (true=TERBUKA, false=TERTUTUP)
//   /control_mode                   (std_msgs/String)  Silang (X): MANUAL, Kotak: STABILIZE, Segitiga: DEPTH_HOLD
//   L1 / R1                         menurunkan / menaikkan speed gain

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
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"

class JoyController : public rclcpp::Node
{
public:
  JoyController()
  : Node("joy_controller")
  {
    // --- Parameter umum ---
    const auto cmd_vel_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    const auto lights_topic = declare_parameter<std::string>(
      "lights_topic", "/model/vaquita/lights_cmd");
    const auto arm_j1_topic = declare_parameter<std::string>(
      "arm_joint_1_topic", "/model/vaquita/arm_joint_1_cmd");
    const auto arm_j2_topic = declare_parameter<std::string>(
      "arm_joint_2_topic", "/model/vaquita/arm_joint_2_cmd");
    const auto arm_j3_topic = declare_parameter<std::string>(
      "arm_joint_3_topic", "/model/vaquita/servo_cmd");
    const auto arm_ext_topic = declare_parameter<std::string>(
      "arm_extension_topic", "/arm_extension");
    const auto gripper_left_topic = declare_parameter<std::string>(
      "gripper_left_topic", "/model/vaquita/gripper_left_cmd");
    const auto gripper_right_topic = declare_parameter<std::string>(
      "gripper_right_topic", "/model/vaquita/gripper_right_cmd");
    const auto gripper_attach_topic = declare_parameter<std::string>(
      "gripper_attach_topic", "/model/vaquita/suction_attach");
    const auto gripper_detach_topic = declare_parameter<std::string>(
      "gripper_detach_topic", "/model/vaquita/suction_detach");
    const auto gripper_state_topic = declare_parameter<std::string>(
      "gripper_state_topic", "/gripper_open");

    const double publish_rate = std::max(1.0, declare_parameter<double>("publish_rate", 20.0));
    dt_ = 1.0 / publish_rate;
    joy_timeout_ = declare_parameter<double>("joy_timeout", 0.5);
    disarm_on_timeout_ = declare_parameter<bool>("disarm_on_timeout", true);
    require_neutral_to_arm_ = declare_parameter<bool>("require_neutral_to_arm", true);
    deadzone_ = std::clamp(declare_parameter<double>("deadzone", 0.10), 0.0, 0.95);

    // --- Skala keluaran ---
    scale_x_ = declare_parameter<double>("scale_x", 1.0);
    scale_y_ = declare_parameter<double>("scale_y", 1.0);
    scale_depth_ = declare_parameter<double>("scale_depth", 1.0);
    scale_yaw_ = declare_parameter<double>("scale_yaw", 1.0);
    scale_roll_ = declare_parameter<double>("scale_roll", 1.0);
    invert_depth_ = declare_parameter<bool>("invert_depth", false);

    // --- Kinematika lipat/panjang lengan manipulator (lipatan ke atas / A-fold) ---
    // fold = 1.0 - arm_extension_ (0 = memanjang penuh, 1 = terlipat penuh)
    // q1 = -arm_fold_angle_1 * fold (bahu naik ke atas)
    // q2 = +arm_fold_angle_2 * fold (siku melipat turun ke depan)
    // q3 = -(q1 + q2)               (pergelangan mengompensasi agar capitan tetap lurus ke depan, pitch total = 0)
    arm_speed_ = std::max(0.05, declare_parameter<double>("arm_speed", 0.8));
    arm_fold_angle_1_ = declare_parameter<double>("arm_fold_angle_1", 1.25);
    arm_fold_angle_2_ = declare_parameter<double>("arm_fold_angle_2", 2.05);
    arm_extension_ = std::clamp(
      declare_parameter<double>("arm_initial_extension", 1.0), 0.0, 1.0);
    lights_on_ = declare_parameter<bool>("lights_initial", true);

    // --- Mekanisme gripper (toggle buka <-> tutup dengan trigger R2 / RT) ---
    gripper_open_ = declare_parameter<bool>("gripper_initial_open", false);
    gripper_open_angle_ = std::clamp(
      declare_parameter<double>("gripper_open_angle", 0.60), 0.05, 0.75);
    gripper_trigger_threshold_ = std::clamp(
      declare_parameter<double>("gripper_trigger_threshold", 0.50), 0.10, 1.50);
    gripper_trigger_release_ = std::clamp(
      declare_parameter<double>("gripper_trigger_release", 0.20),
      0.0, std::max(0.0, gripper_trigger_threshold_ - 0.05));

    // --- Pemetaan axes (layout game_controller_node) ---
    axis_x_ = declare_parameter<int>("axis_x", 1);
    axis_y_ = declare_parameter<int>("axis_y", 0);
    axis_depth_ = declare_parameter<int>("axis_depth", 3);
    axis_yaw_ = declare_parameter<int>("axis_yaw", 2);
    axis_gripper_trigger_ = declare_parameter<int>("axis_gripper_trigger", 5);  // RT / R2

    // --- Pemetaan tombol ---
    btn_arm_toggle_ = declare_parameter<int>("button_arm_toggle", 6);         // START
    btn_lights_toggle_ = declare_parameter<int>("button_lights_toggle", 4);   // SELECT / BACK
    btn_gripper_toggle_ = declare_parameter<int>("button_gripper_toggle", -1);  // opsional fallback tombol R2
    btn_manual_ = declare_parameter<int>("button_mode_manual", 0);
    btn_stabilize_ = declare_parameter<int>("button_mode_stabilize", 2);
    btn_depth_hold_ = declare_parameter<int>("button_mode_depth_hold", 3);
    btn_gain_down_ = declare_parameter<int>("button_gain_down", 9);
    btn_gain_up_ = declare_parameter<int>("button_gain_up", 10);
    btn_arm_extend_ = declare_parameter<int>("button_arm_extend", 11);        // D-pad atas (ex pitch_up)
    btn_arm_fold_ = declare_parameter<int>("button_arm_fold", 12);            // D-pad bawah (ex pitch_down)
    btn_roll_left_ = declare_parameter<int>("button_roll_left", 13);
    btn_roll_right_ = declare_parameter<int>("button_roll_right", 14);

    // --- Speed gain ---
    gain_min_ = declare_parameter<double>("gain_min", 0.1);
    gain_max_ = declare_parameter<double>("gain_max", 1.0);
    gain_step_ = declare_parameter<double>("gain_step", 0.1);
    gain_ = std::clamp(declare_parameter<double>("gain_initial", 0.5), gain_min_, gain_max_);

    // --- Publisher / subscriber ---
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);
    arm_j1_pub_ = create_publisher<std_msgs::msg::Float64>(arm_j1_topic, 10);
    arm_j2_pub_ = create_publisher<std_msgs::msg::Float64>(arm_j2_topic, 10);
    arm_j3_pub_ = create_publisher<std_msgs::msg::Float64>(arm_j3_topic, 10);
    gripper_left_pub_ = create_publisher<std_msgs::msg::Float64>(gripper_left_topic, 10);
    gripper_right_pub_ = create_publisher<std_msgs::msg::Float64>(gripper_right_topic, 10);
    gripper_attach_pub_ = create_publisher<std_msgs::msg::Empty>(gripper_attach_topic, 10);
    gripper_detach_pub_ = create_publisher<std_msgs::msg::Empty>(gripper_detach_topic, 10);

    // Status arming, mode, lampu, gripper, & posisi lengan dikirim "latched" agar subscriber baru langsung sinkron.
    const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
    armed_pub_ = create_publisher<std_msgs::msg::Bool>("armed", latched_qos);
    mode_pub_ = create_publisher<std_msgs::msg::String>("control_mode", latched_qos);
    lights_pub_ = create_publisher<std_msgs::msg::Bool>(lights_topic, latched_qos);
    arm_ext_pub_ = create_publisher<std_msgs::msg::Float64>(arm_ext_topic, latched_qos);
    gripper_state_pub_ = create_publisher<std_msgs::msg::Bool>(gripper_state_topic, latched_qos);

    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
      "joy", 10, std::bind(&JoyController::joyCallback, this, std::placeholders::_1));

    timer_ = create_wall_timer(
      std::chrono::duration<double>(dt_),
      std::bind(&JoyController::publishCommand, this));

    last_joy_time_ = now();
    publishArmed();
    publishMode();
    publishLights();
    publishArmCommands();
    publishGripperState();
    publishGripperCommands();

    RCLCPP_INFO(
      get_logger(),
      "joy_controller siap -> %s | DISARMED | mode %s | gain %.1f | lampu %s | lengan %.0f%% | gripper %s",
      cmd_vel_topic.c_str(), mode_.c_str(), gain_,
      lights_on_ ? "NYALA" : "MATI", arm_extension_ * 100.0,
      gripper_open_ ? "TERBUKA" : "TERTUTUP");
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

    // 2) D-pad: atas/bawah untuk panjangkan/lipat lengan (menggantikan pitch), kiri/kanan untuk roll
    cmd_.angular.y = 0.0;
    arm_dir_ = held(msg->buttons, btn_arm_extend_) - held(msg->buttons, btn_arm_fold_);
    cmd_.angular.x =
      (held(msg->buttons, btn_roll_right_) - held(msg->buttons, btn_roll_left_)) * scale_roll_ * gain_;

    // 3) Tombol (deteksi tepi: hanya saat baru ditekan)
    const auto rising = [&](int idx) {
        return held(msg->buttons, idx) == 1 && held(prev_buttons_, idx) == 0;
      };

    // START: 1 tombol toggle ARMED <-> DISARMED
    if (rising(btn_arm_toggle_)) {
      if (armed_) {
        setArmed(false);
      } else {
        if (require_neutral_to_arm_ && !sticksNeutral()) {
          RCLCPP_WARN(get_logger(), "Arming ditolak: kembalikan semua stick ke netral dulu.");
        } else {
          setArmed(true);
        }
      }
    }

    // SELECT / BACK: toggle kedua lampu depan ROV ON <-> OFF
    if (rising(btn_lights_toggle_)) {
      setLights(!lights_on_);
    }

    // Trigger R2 (RT): 1 trigger toggle buka <-> tutup gripper
    // Mendukung semua konvensi driver:
    //   - game_controller_node: 0.0 -> -1.0 -> 0.0 (atau 0.0 -> +1.0 -> 0.0)
    //   - joy_node normal     : +1.0 -> -1.0 -> +1.0
    //   - joy_node raw js0    : 0.0 -> -1.0 -> +1.0
    bool toggle_gripper = false;
    if (axis_gripper_trigger_ >= 0 &&
      static_cast<std::size_t>(axis_gripper_trigger_) < msg->axes.size())
    {
      const double r2_val = axisAt(*msg, axis_gripper_trigger_);
      if (!r2_calibrated_) {
        r2_rest_ = r2_val;
        r2_calibrated_ = true;
      }
      if (r2_pressed_ && r2_press_sign_ < 0 && std::abs(r2_rest_) < 0.05 && r2_val > 0.8) {
        // Hanya jika awalnya 0.0, ditekan ke negatif, lalu saat dilepas melompat ke +1.0 (raw js0)
        r2_rest_ = r2_val;
        r2_pressed_ = false;
      } else {
        const double r2_diff = r2_val - r2_rest_;
        const double r2_delta = std::abs(r2_diff);
        if (!r2_pressed_ && r2_delta >= gripper_trigger_threshold_) {
          r2_pressed_ = true;
          r2_press_sign_ = (r2_diff < 0.0) ? -1 : 1;
          toggle_gripper = true;
        } else if (r2_pressed_ && r2_delta <= gripper_trigger_release_) {
          r2_pressed_ = false;
        }
      }
    }
    if (rising(btn_gripper_toggle_)) {
      toggle_gripper = true;
    }
    if (toggle_gripper) {
      setGripperOpen(!gripper_open_);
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

  // ---------- Timer: kirim /cmd_vel & posisi lengan secara periodik ----------
  void publishCommand()
  {
    geometry_msgs::msg::Twist out;  // semua nol

    if (have_joy_ && (now() - last_joy_time_).seconds() > joy_timeout_) {
      // Joystick berhenti mengirim data -> keluaran nol demi keselamatan.
      if (!timed_out_) {
        timed_out_ = true;
        arm_dir_ = 0;
        RCLCPP_WARN(get_logger(), "Tidak ada data /joy > %.2f s, output di-nol-kan.", joy_timeout_);
        if (armed_ && disarm_on_timeout_) {
          setArmed(false);
        }
      }
    } else if (have_joy_) {
      if (armed_) {
        out = cmd_;
      }
      if (arm_dir_ != 0) {
        const double prev_ext = arm_extension_;
        arm_extension_ = std::clamp(arm_extension_ + arm_dir_ * arm_speed_ * dt_, 0.0, 1.0);
        if (arm_extension_ <= 0.0 && prev_ext > 0.0) {
          RCLCPP_INFO(get_logger(), "Lengan manipulator: TERLIPAT PENUH (0%%)");
        } else if (arm_extension_ >= 1.0 && prev_ext < 1.0) {
          RCLCPP_INFO(get_logger(), "Lengan manipulator: MEMANJANG PENUH (100%%)");
        }
      }
    }

    cmd_pub_->publish(out);
    publishArmCommands();
    publishGripperCommands();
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

  void setLights(bool on)
  {
    if (lights_on_ == on) {
      return;
    }
    lights_on_ = on;
    publishLights();
    RCLCPP_INFO(get_logger(), "Lampu depan ROV: %s", lights_on_ ? "NYALA" : "MATI");
  }

  void setGripperOpen(bool open)
  {
    if (gripper_open_ == open) {
      return;
    }
    gripper_open_ = open;
    publishGripperState();
    publishGripperCommands();

    std_msgs::msg::Empty trigger_msg;
    if (gripper_open_) {
      gripper_detach_pub_->publish(trigger_msg);
    } else {
      gripper_attach_pub_->publish(trigger_msg);
    }

    RCLCPP_INFO(
      get_logger(), "Gripper: %s",
      gripper_open_ ? "TERBUKA (OPEN)" : "TERTUTUP (CLOSED)");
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

  void publishLights()
  {
    std_msgs::msg::Bool msg;
    msg.data = lights_on_;
    lights_pub_->publish(msg);
  }

  void publishMode()
  {
    std_msgs::msg::String msg;
    msg.data = mode_;
    mode_pub_->publish(msg);
  }

  void publishArmCommands()
  {
    const double fold = 1.0 - arm_extension_;
    const double q1 = -arm_fold_angle_1_ * fold;
    const double q2 = arm_fold_angle_2_ * fold;
    // Kompensasi sudut pergelangan agar pitch total (q1 + q2 + q3) selalu 0 -> capitan tetap lurus ke depan
    const double q3 = -(q1 + q2);

    std_msgs::msg::Float64 m1, m2, m3, mext;
    m1.data = q1;
    m2.data = q2;
    m3.data = q3;
    mext.data = arm_extension_;

    arm_j1_pub_->publish(m1);
    arm_j2_pub_->publish(m2);
    arm_j3_pub_->publish(m3);
    arm_ext_pub_->publish(mext);
  }

  void publishGripperState()
  {
    std_msgs::msg::Bool msg;
    msg.data = gripper_open_;
    gripper_state_pub_->publish(msg);
  }

  void publishGripperCommands()
  {
    std_msgs::msg::Float64 left_msg, right_msg;
    left_msg.data = gripper_open_ ? +gripper_open_angle_ : 0.0;
    right_msg.data = gripper_open_ ? -gripper_open_angle_ : 0.0;
    gripper_left_pub_->publish(left_msg);
    gripper_right_pub_->publish(right_msg);
  }

  // ---------- Anggota ----------
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr armed_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr lights_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr arm_j1_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr arm_j2_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr arm_j3_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr arm_ext_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr gripper_left_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr gripper_right_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr gripper_attach_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr gripper_detach_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gripper_state_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  geometry_msgs::msg::Twist cmd_;
  Buttons prev_buttons_;
  rclcpp::Time last_joy_time_;

  bool armed_{false};
  bool lights_on_{true};
  bool gripper_open_{false};
  bool r2_calibrated_{false};
  bool r2_pressed_{false};
  int r2_press_sign_{0};
  double r2_rest_{0.0};
  double gripper_open_angle_{0.60};
  double gripper_trigger_threshold_{0.50};
  double gripper_trigger_release_{0.20};
  bool have_joy_{false};
  bool timed_out_{false};
  std::string mode_{"MANUAL"};

  double dt_{0.05};
  double joy_timeout_{0.5};
  bool disarm_on_timeout_{true};
  bool require_neutral_to_arm_{true};
  double deadzone_{0.10};
  double scale_x_{1.0}, scale_y_{1.0}, scale_depth_{1.0};
  double scale_yaw_{1.0}, scale_roll_{1.0};
  bool invert_depth_{false};
  double gain_{0.5}, gain_min_{0.1}, gain_max_{1.0}, gain_step_{0.1};

  double arm_extension_{1.0};
  double arm_speed_{0.8};
  double arm_fold_angle_1_{1.25};
  double arm_fold_angle_2_{2.05};
  int arm_dir_{0};

  int axis_x_{1}, axis_y_{0}, axis_depth_{3}, axis_yaw_{2}, axis_gripper_trigger_{5};
  int btn_arm_toggle_{6}, btn_lights_toggle_{4}, btn_gripper_toggle_{-1};
  int btn_manual_{0}, btn_stabilize_{2}, btn_depth_hold_{3};
  int btn_gain_down_{9}, btn_gain_up_{10};
  int btn_arm_extend_{11}, btn_arm_fold_{12}, btn_roll_left_{13}, btn_roll_right_{14};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<JoyController>());
  rclcpp::shutdown();
  return 0;
}
