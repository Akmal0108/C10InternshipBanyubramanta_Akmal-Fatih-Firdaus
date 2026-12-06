#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "geometry_msgs/msg/twist.hpp"

using std::placeholders::_1;

class JoyToCmdVel : public rclcpp::Node
{
public:
  JoyToCmdVel() : Node("joy_to_cmd_vel")
  {
    // Subscriber ke topic /joy
    subscription_ = this->create_subscription<sensor_msgs::msg::Joy>(
      "/joy", 10, std::bind(&JoyToCmdVel::joy_callback, this, _1));

    // Publisher ke topic /cmd_vel
    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    RCLCPP_INFO(this->get_logger(), "Node C++ Controller Joystick Xbox aktif!");
  }

private:
  void joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg)
  {
    auto twist = geometry_msgs::msg::Twist();

    // Pemetaan standar stik Xbox pada ROS 2 joy_node:
    // Pastikan ukuran array axes mencukupi agar tidak terjadi segmentation fault
    if (msg->axes.size() >= 5) {
      twist.linear.x = msg->axes[1] * linear_scale_;   // Analog Kiri Vertikal (Maju/Mundur - X)
      twist.linear.y = msg->axes[0] * linear_scale_;   // Analog Kiri Horizontal (Kiri/Kanan - Y)
      twist.linear.z = msg->axes[4] * linear_scale_;   // Analog Kanan Vertikal (Kedalaman/Depth - Z)
      twist.angular.z = msg->axes[3] * angular_scale_; // Analog Kanan Horizontal (Yaw)
    }

    // Opsional: Tombol A (buttons[0]) untuk Emergency Stop (reset semua ke 0)
    if (!msg->buttons.empty() && msg->buttons[0] == 1) {
      twist = geometry_msgs::msg::Twist();
      RCLCPP_WARN(this->get_logger(), "Emergency Stop ditekan!");
    }

    publisher_->publish(twist);
  }

  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;

  // Faktor pengali kecepatan
  double linear_scale_ = 1.0;
  double angular_scale_ = 1.0;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<JoyToCmdVel>());
  rclcpp::shutdown();
  return 0;
}
