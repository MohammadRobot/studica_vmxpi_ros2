// Copyright (c) 2026 studica_vmxpi_ros2 contributors
// SPDX-License-Identifier: Apache-2.0

// Humble/Harmonic GZ-to-ROS bridge with ordered shutdown for simulation.
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "ros_gz_bridge/ros_gz_bridge.hpp"

namespace
{
std::atomic<bool> stopping{false};
static_assert(std::atomic<bool>::is_always_lock_free);

void request_stop(int)
{
  stopping.store(true, std::memory_order_relaxed);
}

class SimulationBridge final : public ros_gz_bridge::RosGzBridge
{
public:
  // Only the one-way topic syntax used by _launch_gz.py is supported.
  void subscribe(const std::string & mapping)
  {
    const auto at = mapping.find('@');
    const auto bracket = mapping.find('[');
    if (at == std::string::npos || at == 0 || bracket == std::string::npos ||
      bracket <= at + 1 || bracket + 1 == mapping.size() ||
      mapping.find_first_of("@]", at + 1) != std::string::npos)
    {
      throw std::invalid_argument("Expected topic@ros_type[gz_type, got " + mapping);
    }

    ros_gz_bridge::BridgeConfig config;
    config.direction = ros_gz_bridge::BridgeDirection::GZ_TO_ROS;
    config.ros_topic_name = config.gz_topic_name = mapping.substr(0, at);
    config.ros_type_name = mapping.substr(at + 1, bracket - at - 1);
    config.gz_type_name = mapping.substr(bracket + 1);
    const auto before = handles_.size();
    add_bridge(config);
    if (handles_.size() != before + 1) {
      throw std::runtime_error("Could not create bridge for " + mapping);
    }
  }

  bool close()
  {
    // The executor has stopped. Disconnect Gazebo callbacks while the ROS
    // publishers and conversion factories they use are still alive.
    heartbeat_timer_.reset();
    bool ok = true;
    for (const auto & topic : gz_node_->SubscribedTopics()) {
      if (!gz_node_->Unsubscribe(topic)) {
        std::fprintf(stderr, "Failed to unsubscribe %s\n", topic.c_str());
        ok = false;
      }
    }
    // ros_gz_bridge 0.244.12 handles retain shared_from_this(). Release
    // them explicitly so the node can die before the ROS context does.
    handles_.clear();
    gz_node_.reset();
    return ok;
  }
};
}  // namespace

int main(int argc, char ** argv)
{
  // Signal handlers only request an exit. Keep ROS alive until both the
  // executor and the transport endpoints have been destroyed on this thread.
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  auto bridge = std::make_shared<SimulationBridge>();
  const std::weak_ptr<SimulationBridge> lifetime = bridge;
  const std::string name = bridge->get_name();
  bool ok = true;
  try {
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    if (args.size() < 2) {
      throw std::invalid_argument("At least one Gazebo topic is required");
    }
    for (size_t i = 1; i < args.size(); ++i) {
      bridge->subscribe(args[i]);
    }
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(bridge);
    while (!stopping.load(std::memory_order_relaxed) && rclcpp::ok()) {
      executor.spin_once(std::chrono::milliseconds(50));
    }
  } catch (const std::exception & error) {
    std::fprintf(stderr, "Simulation bridge failed: %s\n", error.what());
    ok = false;
  }
  ok = bridge->close() && ok;
  bridge.reset();
  if (!lifetime.expired()) {
    std::fprintf(stderr, "Simulation bridge still owns ROS endpoints at shutdown\n");
    ok = false;
  }
  rclcpp::shutdown();
  if (ok) {
    std::fprintf(stderr, "Simulation bridge shutdown complete: %s\n", name.c_str());
  }
  return ok ? 0 : 1;
}
