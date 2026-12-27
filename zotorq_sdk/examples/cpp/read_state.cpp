// 读取一帧运控状态并打印。

#include <chrono>
#include <cstdio>
#include <memory>
#include <optional>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include "zotorq_msgs/msg/sport_mode_state.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("m7w_state_reader");
  std::optional<zotorq_msgs::msg::SportModeState> state;
  auto qos = rclcpp::QoS(1).best_effort();
  auto sub = node->create_subscription<zotorq_msgs::msg::SportModeState>(
    "/lf/sportmodestate", qos,
    [&state](const zotorq_msgs::msg::SportModeState::SharedPtr msg) { state = *msg; });

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!state && std::chrono::steady_clock::now() < deadline && rclcpp::ok())
  {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  if (!state)
  {
    std::fprintf(stderr, "等待运控状态超时\n");
    rclcpp::shutdown();
    return 1;
  }
  std::printf("运动模式 %d 动作进度 %.2f 运控错误 %d\n",
              state->mode, state->progress, state->error_code);
  rclcpp::shutdown();
  return 0;
}
