#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include "zotorq_api/srv/call.hpp"

namespace zotorq_sdk
{
struct CallResult
{
  std::int32_t code = 0;
  std::string data;
};

/// 在时限内没有收到应答。状态未知，须先查状态再决定是否重发。
class CallTimeout : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

/// `zotorq_api/srv/Call` 的通用 C++ 客户端封装：生成请求 id、构建 JSON 参数、
/// 限时等待、超时清理与应答 `header.id/api_id` 核对。
class CallClient
{
public:
  explicit CallClient(rclcpp::Node::SharedPtr node,
                      const std::string & service_name = "/api/sport");

  bool wait_for_service(double timeout_s);

  CallResult call(std::int64_t api_id, const std::string & parameter = "",
                  double timeout_s = 2.0);

  const std::string & service_name() const noexcept { return service_name_; }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<zotorq_api::srv::Call>::SharedPtr client_;
  std::string service_name_;
  std::atomic<std::int64_t> next_id_;
};
}  // namespace zotorq_sdk
