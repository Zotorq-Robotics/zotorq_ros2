// 监视 M7W 机载感知示例话题：前后雷达点云、前后相机彩色压缩流与相机点云。
// 数据新旧按本机收到数据的时刻（单调时钟）判断，不比较消息时间戳与本机时间。
// 图像与点云的 QoS 沿用驱动，示例以 best_effort、深度 1 订阅，避免积压旧帧。
//
//     ros2 run zotorq_sdk perception_monitor_cpp --side front

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace
{
using Clock = std::chrono::steady_clock;

struct TopicSpec
{
  std::string name;
  bool image = false;
};

std::string describe_image(const sensor_msgs::msg::CompressedImage & msg)
{
  std::ostringstream out;
  out << "压缩图像 " << msg.format << " " << msg.data.size() << " 字节"
      << " frame=" << msg.header.frame_id;
  return out.str();
}

std::string describe_cloud(const sensor_msgs::msg::PointCloud2 & msg)
{
  std::ostringstream out;
  out << "点云 " << msg.width << "×" << msg.height << "（"
      << static_cast<std::uint64_t>(msg.width) * msg.height << " 点） 字段 [";
  for (std::size_t i = 0; i < msg.fields.size(); ++i)
  {
    if (i > 0)
    {
      out << ",";
    }
    out << msg.fields[i].name;
  }
  out << "] frame=" << msg.header.frame_id;
  return out.str();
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

struct Watch
{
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

bool parse_double(const char * text, double & value)
{
  char * end = nullptr;
  value = std::strtod(text, &end);
  return end != text && *end == '\0';
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string side = "both";
  double stale_timeout = 1.0;
  double period = 1.0;
  double duration = 0.0;
  for (int i = 1; i < argc; ++i)
  {
    const std::string option = argv[i];
    if (option == "--side")
    {
      if (i + 1 >= argc)
      {
        std::cerr << "--side 须给出 front、rear 或 both\n";
        return 2;
      }
      side = argv[++i];
      if (side != "front" && side != "rear" && side != "both")
      {
        std::cerr << "--side 须为 front、rear 或 both\n";
        return 2;
      }
      continue;
    }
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

  std::vector<TopicSpec> specs;
  if (side == "both" || side == "front")
  {
    specs.push_back(TopicSpec{"/front_lidar/points", false});
    specs.push_back(TopicSpec{"/front_camera/color/image_raw/compressed", true});
    specs.push_back(TopicSpec{"/front_camera/depth/points", false});
  }
  if (side == "both" || side == "rear")
  {
    specs.push_back(TopicSpec{"/rear_lidar/points", false});
    specs.push_back(TopicSpec{"/rear_camera/color/image_raw/compressed", true});
    specs.push_back(TopicSpec{"/rear_camera/depth/points", false});
  }

  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("m7w_perception_monitor");
  std::vector<Watch> watches(specs.size());
  for (std::size_t i = 0; i < specs.size(); ++i)
  {
    watches[i].name = specs[i].name;
  }
  auto qos = rclcpp::QoS(1).best_effort();
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
  subscriptions.reserve(specs.size());
  for (std::size_t i = 0; i < specs.size(); ++i)
  {
    if (specs[i].image)
    {
      subscriptions.push_back(node->create_subscription<sensor_msgs::msg::CompressedImage>(
        specs[i].name, qos,
        [&watches, i](const sensor_msgs::msg::CompressedImage::SharedPtr msg) {
          watches[i].on_message(describe_image(*msg), Clock::now());
        }));
    }
    else
    {
      subscriptions.push_back(node->create_subscription<sensor_msgs::msg::PointCloud2>(
        specs[i].name, qos,
        [&watches, i](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
          watches[i].on_message(describe_cloud(*msg), Clock::now());
        }));
    }
  }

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
