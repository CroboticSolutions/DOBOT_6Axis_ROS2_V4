// Gazebo -> ROS /clock at a fixed rate of simulation time.
//
// Gazebo publishes its clock after every physics step (1 kHz with 1 ms steps)
// and ros_gz_bridge forwards every one of them. Each node with use_sim_time
// then wakes up 1000 times per second of simulation just to update its clock,
// which keeps Python nodes in particular busy. This bridge forwards the first
// clock message of every 1/rate of simulation time instead.
//
// Parameters:
//   rate      forwarded messages per second of simulation time (default 100;
//             0 = forward every message, like ros_gz_bridge)
//   gz_topic  Gazebo clock topic (default /clock)

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include <ignition/msgs/clock.pb.h>
#include <ignition/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

class ClockBridge : public rclcpp::Node
{
public:
  ClockBridge()
  : Node("clock_bridge")
  {
    // Integer or float (rate:=100 arrives as an integer).
    rcl_interfaces::msg::ParameterDescriptor any_number;
    any_number.dynamic_typing = true;
    const auto value = declare_parameter("rate", rclcpp::ParameterValue(100.0), any_number);
    const double rate = value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ?
      static_cast<double>(value.get<int64_t>()) : value.get<double>();
    const auto topic = declare_parameter<std::string>("gz_topic", "/clock");
    period_ns_ = rate > 0.0 ? static_cast<int64_t>(1e9 / rate) : 1;
    // Reliable, as ros_gz_bridge: compatible with best-effort and reliable readers.
    pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::QoS(10));
    if (!gz_.Subscribe(topic, &ClockBridge::OnClock, this))
      throw std::runtime_error("cannot subscribe to Gazebo topic " + topic);
    RCLCPP_INFO(get_logger(), "Gazebo %s -> ROS /clock, %g Hz of sim time (0 = every step)",
                topic.c_str(), rate);
  }

private:
  void OnClock(const ignition::msgs::Clock & _msg)
  {
    const int64_t t = static_cast<int64_t>(_msg.sim().sec()) * 1000000000LL +
      _msg.sim().nsec();
    // Same period as the last one forwarded: skip. Time going back means the
    // world was reset: forward it.
    if (last_ >= 0 && t >= last_ && t / period_ns_ == last_ / period_ns_)
      return;
    last_ = t;
    rosgraph_msgs::msg::Clock out;
    out.clock.sec = static_cast<int32_t>(_msg.sim().sec());
    out.clock.nanosec = static_cast<uint32_t>(_msg.sim().nsec());
    pub_->publish(out);
  }

  ignition::transport::Node gz_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_;
  int64_t period_ns_{1};
  int64_t last_{-1};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ClockBridge>());
  rclcpp::shutdown();
  return 0;
}
