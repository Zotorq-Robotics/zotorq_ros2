#include "zotorq_sdk/sport_client.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>

#include "zotorq_api/common.hpp"
#include "zotorq_api/sport_api.hpp"

namespace zotorq_sdk
{
SportClient::SportClient(rclcpp::Node::SharedPtr node, const std::string & service_name)
: node_(std::move(node)), call_client_(node_, service_name)
{
  auto qos = rclcpp::QoS(1).best_effort();
  state_sub_ = node_->create_subscription<zotorq_msgs::msg::SportModeState>(
    "/lf/sportmodestate", qos,
    [this](const zotorq_msgs::msg::SportModeState::SharedPtr msg) { on_state(msg); });
}

void SportClient::on_state(const zotorq_msgs::msg::SportModeState::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  state_ = *msg;
}

std::optional<zotorq_msgs::msg::SportModeState> SportClient::state() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return state_;
}

CallResult SportClient::get_state(double timeout_s)
{
  return call(static_cast<std::int64_t>(zotorq_api::sport::api_id::GET_STATE), "", timeout_s);
}

std::int32_t SportClient::move(double vx, double vy, double vyaw, double timeout_s)
{
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(vyaw))
  {
    throw std::invalid_argument("速度须为有限数");
  }
  std::ostringstream parameter;
  parameter.imbue(std::locale::classic());
  parameter << std::setprecision(17)
            << "{\"vx\": " << vx << ", \"vy\": " << vy << ", \"vyaw\": " << vyaw << "}";
  return call(static_cast<std::int64_t>(zotorq_api::sport::api_id::MOVE), parameter.str(),
              timeout_s).code;
}

std::int32_t SportClient::switch_policy(int slot, double timeout_s)
{
  if (slot < 0 || slot > kMaxPolicySlot)
  {
    throw std::invalid_argument("policy_slot 须在 0–255 之间：" + std::to_string(slot));
  }
  return call(static_cast<std::int64_t>(zotorq_api::sport::api_id::SWITCH_POLICY),
              "{\"policy_slot\": " + std::to_string(slot) + "}", timeout_s).code;
}

bool SportClient::spin_until(const std::function<bool()> & condition, double timeout_s)
{
  const auto deadline =
    std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(timeout_s));
  while (!condition())
  {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline)
    {
      return false;
    }
    rclcpp::spin_some(node_);
    const auto remaining =
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
    const auto wait = std::min(remaining, std::chrono::milliseconds(20));
    if (wait.count() > 0)
    {
      std::this_thread::sleep_for(wait);
    }
  }
  return true;
}

bool SportClient::wait_mode(std::int32_t mode, double timeout_s, bool progress_done)
{
  const auto reached = spin_until(
    [this, mode, progress_done]() {
      const auto current = state();
      if (!current)
      {
        return false;
      }
      if (current->mode == kPassive && mode != kPassive)
      {
        return true;
      }
      return current->mode == mode && (!progress_done || current->progress >= 1.0f);
    },
    timeout_s);
  if (!reached)
  {
    return false;
  }
  const auto current = state();
  return current && current->mode == mode && (!progress_done || current->progress >= 1.0f);
}
}  // namespace zotorq_sdk
