// 高层运动示例：起立、进入运动、按给定速度行走一段时间、停车、趴下。
// 每一步都等到 /lf/sportmodestate 确认完成后才进行下一步；被拒绝、超时、进入阻尼或按下 Ctrl-C 时停止，
// 并在退出前调用 StopMove，机器人站立或运动中时再调用 StandDown 交还。被遥控器接管或急停之后不再发送
// 任何请求，机器人由操作者处置。
//
//     ros2 run zotorq_sdk sport_walk_cpp --vx 0.2 --duration 3

#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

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

/// 被遥控器接管或急停：控制权已不在本程序，不得再请求停车或趴下。
class ControlLost : public StepFailed
{
public:
  using StepFailed::StepFailed;
};

/// 按下 Ctrl-C。
class Interrupted : public std::exception
{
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

// 与 SportClient::wait_mode 相同，但分段等待，以便及时响应 Ctrl-C
bool wait_mode(zotorq_sdk::SportClient & client, int32_t mode, double timeout_s, bool progress_done)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
  do
  {
    throw_if_interrupted();
    if (client.wait_mode(mode, 0.1, progress_done)) return true;
    const auto state = client.state();
    if (state && state->mode == zotorq_sdk::kPassive) return false;
  } while (std::chrono::steady_clock::now() < deadline);
  return false;
}

void wait_or_fail(zotorq_sdk::SportClient & client, const std::string & name, int32_t mode,
                  double timeout_s, bool progress_done)
{
  if (!wait_mode(client, mode, timeout_s, progress_done))
  {
    const auto state = client.state();
    const std::string detail = state
      ? "mode=" + std::to_string(state->mode) + " error_code=" + std::to_string(state->error_code)
      : "未收到运动状态";
    throw StepFailed("等待" + name + "失败：" + detail);
  }
}

int walk(zotorq_sdk::SportClient & client, double vx, double vy, double vyaw,
         double duration_s, double period_s, double transition_timeout_s, bool & started)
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
  throw_if_interrupted();
  // 此前若被遥控器接管过，须在接管结束后以 StopMove 确认，Move 才恢复受理。只在起立之前确认一次：
  // 此后再被接管时 Move 返回 4206，本程序随即停止
  require_ok(client, "StopMove", zotorq_api::sport::api_id::STOP_MOVE);
  require_ok(client, "StandUp", zotorq_api::sport::api_id::STAND_UP);
  started = true;
  wait_or_fail(client, "站稳", zotorq_sdk::kStandUp, transition_timeout_s, true);
  require_ok(client, "EnterLocomotion", zotorq_api::sport::api_id::ENTER_LOCOMOTION);
  wait_or_fail(client, "进入运动", zotorq_sdk::kDefaultMode, transition_timeout_s, false);

  int moves = 0;
  const auto end = std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(duration_s));
  auto next_call = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() < end)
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
    ++moves;
    next_call += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(period_s));
    client.spin_until([next_call]() { return std::chrono::steady_clock::now() >= next_call; },
                      period_s);
  }
  return moves;
}

void hand_back(zotorq_sdk::SportClient & client, double transition_timeout_s)
{
  try
  {
    const int32_t stop_code = client.call(api(zotorq_api::sport::api_id::STOP_MOVE)).code;
    std::cout << "StopMove " << stop_code << "\n";
    auto state = client.state();
    if (state && state->mode == zotorq_sdk::kStandUp)
    {
      // 起立中不受理 StandDown，须等站稳
      client.wait_mode(zotorq_sdk::kStandUp, transition_timeout_s, true);
      state = client.state();
    }
    if (state && (state->mode == zotorq_sdk::kStandUp ||
                  state->mode == zotorq_sdk::kDefaultMode))
    {
      const int32_t down_code = client.call(api(zotorq_api::sport::api_id::STAND_DOWN)).code;
      std::cout << "StandDown " << down_code << "\n";
      if (down_code == kOk && !client.wait_mode(zotorq_sdk::kStandby, transition_timeout_s))
      {
        std::cerr << "未在时限内回到待机\n";
      }
    }
  }
  catch (const zotorq_sdk::CallTimeout & error)
  {
    std::cerr << "交还时调用超时：" << error.what() << "\n";
  }
  catch (const std::exception & error)
  {
    std::cerr << "交还失败：" << error.what() << "\n";
  }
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
  double vx = 0.0;
  double vy = 0.0;
  double vyaw = 0.0;
  double duration_s = 3.0;
  double period_s = 0.1;
  double transition_timeout_s = 15.0;
  for (int i = 1; i < argc; ++i)
  {
    const std::string option = argv[i];
    double * target = nullptr;
    if (option == "--vx") target = &vx;
    else if (option == "--vy") target = &vy;
    else if (option == "--vyaw") target = &vyaw;
    else if (option == "--duration") target = &duration_s;
    else if (option == "--period") target = &period_s;
    else if (option == "--transition-timeout") target = &transition_timeout_s;
    else
    {
      std::cerr << "未知参数：" << option << "\n";
      return 2;
    }
    if (i + 1 >= argc || !parse_double(argv[i + 1], *target))
    {
      std::cerr << option << " 须给出数值\n";
      return 2;
    }
    ++i;
  }
  if (!(period_s > 0.0 && period_s < 0.5))
  {
    std::cerr << "--period 须大于 0、小于 0.5\n";
    return 2;
  }

  // rclcpp 缺省的信号处理在 Ctrl-C 时关闭上下文，此后无法再调用服务交还机器人
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_sigint);
  auto node = rclcpp::Node::make_shared("m7w_sport_walk");
  zotorq_sdk::SportClient client(node);
  bool started = false;
  int result = 0;
  try
  {
    if (!client.wait_for_service(5.0))
    {
      std::cerr << "5 s 内未发现 /api/sport\n";
      rclcpp::shutdown();
      return 2;
    }
    const int moves = walk(client, vx, vy, vyaw, duration_s, period_s,
                           transition_timeout_s, started);
    std::cout << "行走完成，Move 调用 " << moves << " 次\n";
  }
  catch (const Interrupted &)
  {
    std::cerr << "已中断，停车并趴下；再次按 Ctrl-C 立即退出\n";
    result = 130;
  }
  catch (const ControlLost & error)
  {
    std::cerr << error.what() << "。已停止发送，机器人由操作者处置\n";
    started = false;
    result = 1;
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

  const auto state = client.state();
  if (started && state && state->mode != zotorq_sdk::kPassive)
  {
    hand_back(client, transition_timeout_s);
  }
  rclcpp::shutdown();
  return result;
}
