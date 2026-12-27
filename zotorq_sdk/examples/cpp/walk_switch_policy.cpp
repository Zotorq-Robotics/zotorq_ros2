// 行走中换策略示例：以一个策略走一段，停下，切换到另一个策略，再走，用于应对不同地形。
//
// 起立、进入运动后以当前槽位行走 --duration 秒，然后对 --slots 依次：停车、SwitchPolicy、读回确认、
// 行走。走完后停车、趴下。策略切换后运控有一段过渡（约 1 s），期间不跟随速度指令，故切换前后各停车
// --settle 秒。被拒绝、超时、进入阻尼或按下 Ctrl-C 时停止，并在退出前调用 StopMove，机器人站立或运动
// 中时再调用 StandDown 交还，槽位恢复为起始值。被遥控器接管或急停之后不再发送任何请求，机器人由操作者
// 处置。可用槽位随机型与配置而定；起始槽位为当前所选槽位。
//
//     ros2 run zotorq_sdk walk_switch_policy_cpp --vx 0.2 --slots 2 0

#include <chrono>
#include <csignal>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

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

/// 被遥控器接管或急停：控制权已不在本程序，不得再请求停车、切换或趴下。
class ControlLost : public StepFailed
{
public:
  using StepFailed::StepFailed;
};

/// 按下 Ctrl-C。
class Interrupted : public std::exception
{
};

struct Options
{
  std::vector<int> slots;
  double vx = 0.0;
  double vy = 0.0;
  double vyaw = 0.0;
  double duration_s = 3.0;
  double settle_s = 1.5;
  double period_s = 0.1;
  double confirm_timeout_s = 2.0;
  double transition_timeout_s = 15.0;
};

volatile std::sig_atomic_t g_interrupted = 0;

// 第一次 Ctrl-C 只置位，由主流程停车并趴下；恢复缺省处理后，再次按下即终止进程
extern "C" void on_sigint(int signal_number)
{
  g_interrupted = 1;
  std::signal(signal_number, SIG_DFL);
}

void throw_if_interrupted()
{
  if (g_interrupted) throw Interrupted();
}

// 起始槽位的取值：本程序尚未起立机器人，或控制权已交出，退出时不做任何交还
constexpr int kNoSlot = -1;

constexpr int32_t kOk = static_cast<int32_t>(zotorq_api::common::code::OK);
constexpr int32_t kStateNotAllowed = static_cast<int32_t>(zotorq_api::sport::code::STATE_NOT_ALLOWED);
constexpr int32_t kCallerLocked = static_cast<int32_t>(zotorq_api::sport::code::CALLER_LOCKED);

int32_t api(zotorq_api::sport::api_id id)
{
  return static_cast<int32_t>(id);
}

void require_ok(zotorq_sdk::SportClient & client, const std::string & name,
                zotorq_api::sport::api_id id)
{
  const int32_t code = client.call(api(id)).code;
  if (code == kCallerLocked)
  {
    throw ControlLost(name + " 返回 4208：遥控器已急停，须由遥控器解除");
  }
  if (code != kOk)
  {
    throw StepFailed(name + " 被拒绝，header.code=" + std::to_string(code));
  }
}

// 与 SportClient::wait_mode 相同，但分段等待，以便及时响应 Ctrl-C；未达到时抛出 StepFailed
void wait_or_fail(zotorq_sdk::SportClient & client, const std::string & name, int32_t mode,
                  double timeout_s, bool progress_done)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
  while (true)
  {
    throw_if_interrupted();
    if (client.wait_mode(mode, 0.1, progress_done)) return;
    const auto state = client.state();
    if ((state && state->mode == zotorq_sdk::kPassive) ||
        std::chrono::steady_clock::now() >= deadline)
    {
      const std::string detail = state
        ? "mode=" + std::to_string(state->mode) + " error_code=" + std::to_string(state->error_code)
        : "未收到运动状态";
      throw StepFailed("等待" + name + "失败：" + detail);
    }
  }
}

// 以 period_s 为间隔调用 Move 持续 duration_s 秒；零速即停车
void drive(zotorq_sdk::SportClient & client, double vx, double vy, double vyaw,
           double duration_s, double period_s)
{
  using Clock = std::chrono::steady_clock;
  const auto period = std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(period_s));
  const auto end = Clock::now() +
    std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(duration_s));
  auto next_call = Clock::now();
  while (Clock::now() < end)
  {
    throw_if_interrupted();
    const int32_t code = client.move(vx, vy, vyaw);
    if (code == kStateNotAllowed)
    {
      throw ControlLost("Move 返回 4206：已被遥控接管或已离开运动状态");
    }
    if (code == kCallerLocked)
    {
      throw ControlLost("Move 返回 4208：遥控器已急停，须由遥控器解除");
    }
    if (code != kOk)
    {
      throw StepFailed("Move 被拒绝，header.code=" + std::to_string(code));
    }
    next_call += period;
    client.spin_until([next_call]() { return Clock::now() >= next_call; }, period_s);
  }
}

// 切换到槽位 slot，等 SportModeState 读回
void switch_slot(zotorq_sdk::SportClient & client, int slot, double confirm_timeout_s)
{
  throw_if_interrupted();
  const int32_t code = client.switch_policy(slot);
  if (code != kOk)
  {
    throw StepFailed("SwitchPolicy(" + std::to_string(slot) + ") 被拒绝，header.code=" +
                     std::to_string(code));
  }
  if (!client.spin_until([&client, slot]() { return client.state()->policy_slot == slot; },
                         confirm_timeout_s))
  {
    throw StepFailed("SportModeState.policy_slot 未变为 " + std::to_string(slot) + "：当前为 " +
                     std::to_string(client.state()->policy_slot));
  }
}

// 执行一次完整流程。initial_slot 在 StandUp 受理后置为起始槽位
void walk_and_switch(zotorq_sdk::SportClient & client, const Options & o, int & initial_slot)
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
  int slot = initial->policy_slot;

  throw_if_interrupted();
  // 确认此前已结束的遥控接管
  require_ok(client, "StopMove", zotorq_api::sport::api_id::STOP_MOVE);
  require_ok(client, "StandUp", zotorq_api::sport::api_id::STAND_UP);
  initial_slot = slot;
  wait_or_fail(client, "站稳", zotorq_sdk::kStandUp, o.transition_timeout_s, true);
  require_ok(client, "EnterLocomotion", zotorq_api::sport::api_id::ENTER_LOCOMOTION);
  wait_or_fail(client, "进入运动", zotorq_sdk::kDefaultMode, o.transition_timeout_s, false);

  const auto halt = [&client, &o]() { drive(client, 0.0, 0.0, 0.0, o.settle_s, o.period_s); };
  const auto walk = [&client, &o, &slot]()
    {
      std::cout << "槽位 " << slot << "：行走 " << o.duration_s << " s" << std::endl;
      drive(client, o.vx, o.vy, o.vyaw, o.duration_s, o.period_s);
    };
  halt();
  walk();
  for (const int target : o.slots)
  {
    halt();
    std::cout << "停车，切换策略槽位 " << slot << " → " << target << std::endl;
    switch_slot(client, target, o.confirm_timeout_s);
    slot = target;
    halt();
    walk();
  }
  halt();
}

// 停车、趴下、恢复起始槽位。尽力而为：每一步失败只报告。返回是否已回到待机
bool hand_back(zotorq_sdk::SportClient & client, int initial_slot, double transition_timeout_s)
{
  try
  {
    const int32_t stop_code = client.call(api(zotorq_api::sport::api_id::STOP_MOVE)).code;
    std::cout << "StopMove " << stop_code << "\n";
    auto state = client.state();
    if (state && state->mode == zotorq_sdk::kStandUp)
    {
      client.wait_mode(zotorq_sdk::kStandUp, transition_timeout_s, true);  // 起立中不受理趴下
      state = client.state();
    }
    if (state && (state->mode == zotorq_sdk::kStandUp ||
                  state->mode == zotorq_sdk::kDefaultMode))
    {
      const int32_t down_code = client.call(api(zotorq_api::sport::api_id::STAND_DOWN)).code;
      std::cout << "StandDown " << down_code << "\n";
    }
    if (!client.wait_mode(zotorq_sdk::kStandby, transition_timeout_s))
    {
      std::cerr << "未回到待机，请确认机器人状态\n";
      return false;
    }
    if (client.state()->policy_slot != initial_slot)
    {
      const int32_t code = client.switch_policy(initial_slot);
      std::cout << "槽位恢复为 " << initial_slot << "：SwitchPolicy " << code << "\n";
    }
    return true;
  }
  catch (const std::exception & error)
  {
    std::cerr << "交还失败：" << error.what() << "\n";
    return false;
  }
}

bool parse_double(const char * text, double & value)
{
  char * end = nullptr;
  value = std::strtod(text, &end);
  return end != text && *end == '\0';
}

bool parse_slot(const char * text, int & value)
{
  char * end = nullptr;
  const long parsed = std::strtol(text, &end, 10);
  if (end == text || *end != '\0' || parsed < 0 || parsed > zotorq_sdk::kMaxPolicySlot)
  {
    return false;
  }
  value = static_cast<int>(parsed);
  return true;
}

// 参数非法时打印原因并返回 false
bool parse_args(int argc, char ** argv, Options & o)
{
  for (int i = 1; i < argc; ++i)
  {
    const std::string option = argv[i];
    if (option == "--slots")
    {
      int slot = 0;
      while (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0)
      {
        if (!parse_slot(argv[++i], slot))
        {
          std::cerr << "--slots 须为 0–" << zotorq_sdk::kMaxPolicySlot << " 之间的整数\n";
          return false;
        }
        o.slots.push_back(slot);
      }
      continue;
    }
    double * target = nullptr;
    if (option == "--vx") target = &o.vx;
    else if (option == "--vy") target = &o.vy;
    else if (option == "--vyaw") target = &o.vyaw;
    else if (option == "--duration") target = &o.duration_s;
    else if (option == "--settle") target = &o.settle_s;
    else if (option == "--period") target = &o.period_s;
    else if (option == "--confirm-timeout") target = &o.confirm_timeout_s;
    else if (option == "--transition-timeout") target = &o.transition_timeout_s;
    else
    {
      std::cerr << "未知参数：" << option << "\n";
      return false;
    }
    if (i + 1 >= argc || !parse_double(argv[i + 1], *target))
    {
      std::cerr << option << " 须给出数值\n";
      return false;
    }
    ++i;
  }
  if (o.slots.empty())
  {
    std::cerr << "须以 --slots 给出依次切换到的策略槽位号，例如 --slots 2 0\n";
    return false;
  }
  if (!(o.settle_s >= 0.5))
  {
    std::cerr << "--settle 不得小于 0.5\n";
    return false;
  }
  if (!(o.period_s > 0.0 && o.period_s < 0.5))
  {
    std::cerr << "--period 须大于 0、小于 0.5\n";
    return false;
  }
  return true;
}
}  // namespace

int main(int argc, char ** argv)
{
  Options options;
  if (!parse_args(argc, argv, options)) return 2;

  // rclcpp 缺省的信号处理在 Ctrl-C 时关闭上下文，此后无法再调用服务交还机器人
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_sigint);
  auto node = rclcpp::Node::make_shared("m7w_walk_switch_policy");
  zotorq_sdk::SportClient client(node);
  int initial_slot = kNoSlot;  // 只交还本程序起立的机器人
  int result = 0;
  try
  {
    if (!client.wait_for_service(5.0))
    {
      std::cerr << "5 s 内未发现 /api/sport\n";
      rclcpp::shutdown();
      return 2;
    }
    walk_and_switch(client, options, initial_slot);
  }
  catch (const Interrupted &)
  {
    std::cerr << "已中断，停车并趴下；再次按 Ctrl-C 立即退出\n";
    result = 130;
  }
  catch (const ControlLost & error)
  {
    std::cerr << error.what() << "。已停止发送，机器人由操作者处置\n";
    initial_slot = kNoSlot;
    result = 1;
  }
  catch (const std::exception & error)  // StepFailed、CallTimeout 与其他调用失败
  {
    std::cerr << error.what() << "\n";
    result = 1;
  }

  const auto state = client.state();
  if (initial_slot != kNoSlot && state && state->mode != zotorq_sdk::kPassive)
  {
    if (!hand_back(client, initial_slot, options.transition_timeout_s) && result == 0)
    {
      result = 1;
    }
  }
  rclcpp::shutdown();
  if (result == 0) std::cout << "完成\n";
  return result;
}
