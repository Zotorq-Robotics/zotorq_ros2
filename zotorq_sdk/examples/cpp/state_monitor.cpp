// 监视 M7W 已开放的 5 个状态话题：是否收到、接收频率、数据是否过期。
// 数据新旧按本机收到数据的时刻（单调时钟）判断，不比较消息时间戳与本机时间。

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include "zotorq_msgs/msg/low_state.hpp"
#include "zotorq_msgs/msg/sport_mode_state.hpp"

namespace
{
using Clock = std::chrono::steady_clock;

const char * mode_name(int32_t mode)
{
  using State = zotorq_msgs::msg::SportModeState;
  switch (mode)
  {
    case State::MODE_STANDBY: return "STANDBY";
    case State::MODE_STAND_UP: return "STAND_UP";
    case State::MODE_DEFAULT: return "DEFAULT_MODE";
    case State::MODE_STAND_DOWN: return "STAND_DOWN";
    case State::MODE_PASSIVE: return "PASSIVE";
    case State::MODE_CARRY: return "CARRY";
    default: return "未知";
  }
}

std::string mode_text(int32_t mode)
{
  return std::to_string(mode) + "(" + mode_name(mode) + ")";
}

std::string describe_state(const zotorq_msgs::msg::SportModeState & msg)
{
  std::ostringstream out;
  out << std::fixed << std::setprecision(2)
      << "mode=" << mode_text(msg.mode) << " progress=" << msg.progress
      << " error_code=" << msg.error_code;
  return out.str();
}

std::string describe_lowstate(const zotorq_msgs::msg::LowState & msg)
{
  const auto & bms = msg.bms_state;
  if (bms.header.stamp.sec == 0 && bms.header.stamp.nanosec == 0)
  {
    return "电池：尚无样本";
  }
  if (bms.soh == 0)
  {
    return "电池：电量不可用（soh=0）";
  }
  return "电池：" + std::to_string(static_cast<int>(bms.soc)) + "%";
}

bool has_odom_to_base(const tf2_msgs::msg::TFMessage & msg)
{
  for (const auto & transform : msg.transforms)
  {
    if (transform.header.frame_id == "odom" && transform.child_frame_id == "base_link")
    {
      return true;
    }
  }
  return false;
}

std::string freshness(std::optional<Clock::time_point> last_rx, Clock::time_point now,
                      double stale_timeout)
{
  if (!last_rx)
  {
    return "未收到";
  }
  return std::chrono::duration<double>(now - *last_rx).count() <= stale_timeout ? "正常" : "已过期";
}

struct Watch
{
  explicit Watch(std::string topic) : name(std::move(topic)) {}

  std::string name;
  std::string summary;
  int window_count = 0;
  std::optional<Clock::time_point> last_rx;

  void on_message(std::string text, Clock::time_point now)
  {
    ++window_count;
    last_rx = now;
    summary = std::move(text);
  }
};

std::string age_text(std::optional<Clock::time_point> last_rx, Clock::time_point now)
{
  if (!last_rx)
  {
    return "";
  }
  std::ostringstream out;
  out << std::fixed << std::setprecision(2)
      << std::chrono::duration<double>(now - *last_rx).count() << " s 前";
  return out.str();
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
  double stale_timeout = 0.5;
  double period = 1.0;
  double duration = 0.0;
  for (int i = 1; i < argc; ++i)
  {
    const std::string option = argv[i];
    double * target = nullptr;
    if (option == "--stale-timeout") target = &stale_timeout;
    else if (option == "--period") target = &period;
    else if (option == "--duration") target = &duration;
    else
    {
      std::cerr << "未知参数：" << option << "\n";
      return 2;
    }
    if (i + 1 >= argc || !parse_double(argv[i + 1], *target) || *target < 0.0)
    {
      std::cerr << option << " 须给出非负数值\n";
      return 2;
    }
    ++i;
  }
  if (!(period > 0.0))
  {
    std::cerr << "--period 须大于 0\n";
    return 2;
  }

  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("m7w_state_monitor");
  std::array<Watch, 5> watches{
    Watch{"/lf/sportmodestate"}, Watch{"/lf/lowstate"}, Watch{"/imu/data"},
    Watch{"/odom"}, Watch{"/tf"}};

  auto best_effort = []() {
      auto qos = rclcpp::QoS(1);
      qos.best_effort();
      return qos;
    };
  auto state_sub = node->create_subscription<zotorq_msgs::msg::SportModeState>(
    "/lf/sportmodestate", best_effort(),
    [&watches](const zotorq_msgs::msg::SportModeState::SharedPtr msg) {
      watches[0].on_message(describe_state(*msg), Clock::now());
    });
  auto lowstate_sub = node->create_subscription<zotorq_msgs::msg::LowState>(
    "/lf/lowstate", best_effort(),
    [&watches](const zotorq_msgs::msg::LowState::SharedPtr msg) {
      watches[1].on_message(describe_lowstate(*msg), Clock::now());
    });
  auto imu_sub = node->create_subscription<sensor_msgs::msg::Imu>(
    "/imu/data", best_effort(),
    [&watches](const sensor_msgs::msg::Imu::SharedPtr) {
      watches[2].on_message("", Clock::now());
    });
  auto odom_sub = node->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", rclcpp::QoS(10),
    [&watches](const nav_msgs::msg::Odometry::SharedPtr) {
      watches[3].on_message("", Clock::now());
    });
  auto tf_sub = node->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf", rclcpp::QoS(100),
    [&watches](const tf2_msgs::msg::TFMessage::SharedPtr msg) {
      if (has_odom_to_base(*msg))
      {
        watches[4].on_message("", Clock::now());
      }
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto start = Clock::now();
  auto next_report = start + std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(period));
  while (rclcpp::ok())
  {
    const auto now = Clock::now();
    const double elapsed = std::chrono::duration<double>(now - start).count();
    if (duration > 0.0 && elapsed >= duration)
    {
      break;
    }
    if (now >= next_report)
    {
      std::cout << "--- " << std::fixed << std::setprecision(1) << elapsed << " s\n";
      for (auto & watch : watches)
      {
        const std::string state = freshness(watch.last_rx, now, stale_timeout);
        const double rate = watch.window_count / period;
        watch.window_count = 0;
        std::cout << watch.name << " " << state << " " << std::fixed << std::setprecision(1)
                  << rate << " Hz  " << age_text(watch.last_rx, now) << " "
                  << (state == "正常" ? watch.summary : "") << "\n";
      }
      std::cout.flush();
      next_report += std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(period));
    }
    // 有消息即处理，不另行休眠：订阅队列深度为 1，两次处理之间休眠会丢弃消息，使频率偏低
    const auto wait = std::chrono::duration_cast<std::chrono::nanoseconds>(
      next_report - Clock::now());
    executor.spin_once(std::clamp<std::chrono::nanoseconds>(
      wait, std::chrono::nanoseconds(0), std::chrono::milliseconds(100)));
  }
  rclcpp::shutdown();
  return 0;
}
