#include <chrono>
#include <csignal>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <gz/msgs/clock.pb.h>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <ros_gz_bridge/ros_gz_bridge.hpp>

namespace
{
volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }

class SimulationBridge : public ros_gz_bridge::RosGzBridge
{
public:
  void configure_navigation()
  {
    const auto path = declare_parameter<std::string>("navigation_config", "");
    if (path.empty()) {
      return;  // Standard config_file handling for mapping, localization and legacy launches.
    }
    for (const auto & config : ros_gz_bridge::readFromYamlFile(path)) {
      if (config.ros_topic_name != "/clock") {
        add_bridge(config);
        continue;
      }
      auto publisher = create_publisher<rosgraph_msgs::msg::Clock>(
        config.ros_topic_name, config.PublisherQoS());
      // Use the simulation timestamp, never wall time. Forward resets immediately.
      // The transport owns the callback, so it must not depend on the node's lifetime.
      std::function<void(const gz::msgs::Clock &)> forward =
        [publisher, last = std::int64_t{-1}](const gz::msgs::Clock & msg) mutable {
          const auto & sim = msg.sim();
          const auto now = sim.sec() * 1000000000LL + sim.nsec();
          if (last >= 0 && now >= last && now - last < 10000000LL) {
            return;
          }
          rosgraph_msgs::msg::Clock clock;
          clock.clock.sec = sim.sec();
          clock.clock.nanosec = sim.nsec();
          publisher->publish(clock);
          last = now;
        };
      if (!gz_node_->Subscribe(config.gz_topic_name, forward)) {
        throw std::runtime_error("Cannot subscribe to Gazebo simulation time");
      }
    }
  }

  void release()
  {
    heartbeat_timer_->cancel();
    // Break the ownership cycles in older bridge libraries before shutting down ROS.
    handles_.clear();
    services_.clear();
    gz_node_.reset();
  }
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, stop);
  std::signal(SIGTERM, stop);
  auto node = std::make_shared<SimulationBridge>();
  rclcpp::executors::SingleThreadedExecutor executor;
  node->configure_navigation();
  executor.add_node(node);
  while (running && rclcpp::ok()) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  executor.remove_node(node);
  node->release();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
