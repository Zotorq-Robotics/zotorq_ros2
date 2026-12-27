#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include "zotorq_msgs/msg/sport_mode_state.hpp"
#include "zotorq_sdk/call_client.hpp"

namespace zotorq_sdk
{
inline constexpr std::int32_t kStandby = zotorq_msgs::msg::SportModeState::MODE_STANDBY;
inline constexpr std::int32_t kStandUp = zotorq_msgs::msg::SportModeState::MODE_STAND_UP;
inline constexpr std::int32_t kDefaultMode = zotorq_msgs::msg::SportModeState::MODE_DEFAULT;
inline constexpr std::int32_t kStandDown = zotorq_msgs::msg::SportModeState::MODE_STAND_DOWN;
inline constexpr std::int32_t kPassive = zotorq_msgs::msg::SportModeState::MODE_PASSIVE;
inline constexpr std::int32_t kCarry = zotorq_msgs::msg::SportModeState::MODE_CARRY;
inline constexpr int kMaxPolicySlot = 255;  // policy_slot 为 uint8

/// `/api/sport` 客户端封装：在 CallClient 之上增加
/// `get_state`/`move`/`switch_policy`/`wait_mode`，并订阅 `/lf/sportmodestate` 保存最新一帧运动状态。
class SportClient
{
public:
  explicit SportClient(rclcpp::Node::SharedPtr node,
                       const std::string & service_name = "/api/sport");

  bool wait_for_service(double timeout_s) { return call_client_.wait_for_service(timeout_s); }

  CallResult call(std::int64_t api_id, const std::string & parameter = "",
                  double timeout_s = 2.0)
  {
    return call_client_.call(api_id, parameter, timeout_s);
  }

  CallResult get_state(double timeout_s = 2.0);

  std::int32_t move(double vx, double vy, double vyaw, double timeout_s = 1.0);

  /// 切换运控策略槽位（SwitchPolicy），返回 header.code。受理只表示槽位已选定，
  /// 以 `SportModeState.policy_slot` 或 GetState 读回确认。
  /// slot 不在 0–255 之间时抛出 std::invalid_argument，不发送请求。
  std::int32_t switch_policy(int slot, double timeout_s = 2.0);

  /// 处理回调直到 condition() 为真；超时返回 false。
  bool spin_until(const std::function<bool()> & condition, double timeout_s);

  /// 等待 mode（progress_done 为真时还要求 progress >= 1）；进入阻尼时提前返回 false。
  bool wait_mode(std::int32_t mode, double timeout_s, bool progress_done = false);

  std::optional<zotorq_msgs::msg::SportModeState> state() const;

private:
  void on_state(const zotorq_msgs::msg::SportModeState::SharedPtr msg);

  rclcpp::Node::SharedPtr node_;
  CallClient call_client_;
  rclcpp::Subscription<zotorq_msgs::msg::SportModeState>::SharedPtr state_sub_;
  mutable std::mutex state_mutex_;
  std::optional<zotorq_msgs::msg::SportModeState> state_;
};
}  // namespace zotorq_sdk
