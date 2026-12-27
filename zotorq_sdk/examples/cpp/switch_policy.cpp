// 策略切换示例：在待机状态下以 SwitchPolicy 选择运控策略槽位，并读回确认。
// 只在待机且无错误时发送 SwitchPolicy；受理后等待 /lf/sportmodestate 的 policy_slot 变为所选
// 槽位，再打印 GetState 的返回（其 policy_slot 与 SportModeState 相同）。所选槽位在下次进入
// 运动时生效。本示例不起立、不运动。
//
//     ros2 run zotorq_sdk switch_policy_cpp --slot 1

#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include "zotorq_api/common.hpp"
#include "zotorq_api/sport_api.hpp"
#include "zotorq_sdk/sport_client.hpp"

namespace
{
class StepFailed : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

constexpr int32_t kOk = static_cast<int32_t>(zotorq_api::common::code::OK);

std::string rejection(int32_t code)
{
  namespace common = zotorq_api::common;
  namespace sport = zotorq_api::sport;
  if (code == static_cast<int32_t>(common::code::INVALID_PARAM)) return "参数非法";
  if (code == static_cast<int32_t>(sport::code::NOT_INITIALIZED))
    return "所选槽位未配置或未加载，或运控尚未就绪";
  if (code == static_cast<int32_t>(sport::code::STATE_NOT_ALLOWED)) return "当前状态不允许切换";
  if (code == static_cast<int32_t>(sport::code::GUARD_LIMITED))
    return "整机限制（电量过低等）禁止所选槽位";
  if (code == static_cast<int32_t>(sport::code::CALLER_LOCKED))
    return "遥控器已急停，须由遥控器解除";
  return "被拒绝";
}

// 切换到槽位 slot 并读回确认；返回切换前的槽位。
int switch_slot(zotorq_sdk::SportClient & client, int slot, double confirm_timeout_s)
{
  if (!client.spin_until([&client]() { return client.state().has_value(); }, 5.0))
  {
    throw StepFailed("5 s 内未收到 /lf/sportmodestate");
  }
  const auto initial = client.state();
  if (initial->mode != zotorq_sdk::kStandby || initial->error_code != 0)
  {
    throw StepFailed("起始状态须为待机且无错误：mode=" + std::to_string(initial->mode) +
                     " error_code=" + std::to_string(initial->error_code));
  }
  const int before = initial->policy_slot;

  const int32_t code = client.switch_policy(slot);
  if (code != kOk)
  {
    throw StepFailed("SwitchPolicy 返回 " + std::to_string(code) + "：" + rejection(code));
  }

  if (!client.spin_until([&client, slot]() { return client.state()->policy_slot == slot; },
                         confirm_timeout_s))
  {
    throw StepFailed(std::to_string(confirm_timeout_s) + " s 内 SportModeState.policy_slot 未变为 " +
                     std::to_string(slot) + "：当前为 " +
                     std::to_string(client.state()->policy_slot));
  }
  // 解析 JSON 须另选 JSON 库，本示例只打印原文
  const auto reply = client.get_state();
  if (reply.code != kOk)
  {
    throw StepFailed("GetState 失败，header.code=" + std::to_string(reply.code));
  }
  std::cout << "GetState " << reply.data << "\n";
  return before;
}

bool parse_int(const char * text, int & value)
{
  char * end = nullptr;
  const long parsed = std::strtol(text, &end, 10);
  if (end == text || *end != '\0' || parsed < -1000000 || parsed > 1000000) return false;
  value = static_cast<int>(parsed);
  return true;
}

bool parse_double(const char * text, double & value)
{
  char * end = nullptr;
  value = std::strtod(text, &end);
  return end != text && *end == '\0';
}
}  // namespace

int main(int argc, char ** argv)
{
  int slot = -1;
  bool has_slot = false;
  double confirm_timeout_s = 2.0;
  for (int i = 1; i < argc; ++i)
  {
    const std::string option = argv[i];
    if (i + 1 >= argc)
    {
      std::cerr << option << " 须给出数值\n";
      return 2;
    }
    if (option == "--slot")
    {
      if (!parse_int(argv[i + 1], slot))
      {
        std::cerr << "--slot 须为整数\n";
        return 2;
      }
      has_slot = true;
    }
    else if (option == "--confirm-timeout")
    {
      if (!parse_double(argv[i + 1], confirm_timeout_s))
      {
        std::cerr << "--confirm-timeout 须给出数值\n";
        return 2;
      }
    }
    else
    {
      std::cerr << "未知参数：" << option << "\n";
      return 2;
    }
    ++i;
  }
  if (!has_slot || slot < 0 || slot > zotorq_sdk::kMaxPolicySlot)
  {
    std::cerr << "须给出 --slot，取值 0–" << zotorq_sdk::kMaxPolicySlot << "\n";
    return 2;
  }
  if (!(confirm_timeout_s > 0.0))
  {
    std::cerr << "--confirm-timeout 须大于 0\n";
    return 2;
  }

  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("m7w_switch_policy");
  zotorq_sdk::SportClient client(node);
  int result = 0;
  try
  {
    if (!client.wait_for_service(5.0))
    {
      std::cerr << "5 s 内未发现 /api/sport\n";
      result = 2;
    }
    else
    {
      const int before = switch_slot(client, slot, confirm_timeout_s);
      std::cout << "策略槽位 " << before << " → " << slot << "，下次进入运动时生效\n";
    }
  }
  catch (const StepFailed & error)
  {
    std::cerr << error.what() << "\n";
    result = 1;
  }
  catch (const zotorq_sdk::CallTimeout & error)
  {
    std::cerr << error.what() << "\n";
    result = 1;
  }
  catch (const std::exception & error)
  {
    std::cerr << "调用失败：" << error.what() << "\n";
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
