#include "zotorq_sdk/call_client.hpp"

#include <chrono>
#include <string>
#include <utility>

namespace zotorq_sdk
{
namespace
{
std::chrono::nanoseconds to_ns(double seconds)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(seconds));
}
}  // namespace

CallClient::CallClient(rclcpp::Node::SharedPtr node, const std::string & service_name)
: node_(std::move(node)),
  service_name_(service_name),
  next_id_((static_cast<std::int64_t>(
      std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count()) << 16) + 1)
{
  client_ = node_->create_client<zotorq_api::srv::Call>(service_name_);
}

bool CallClient::wait_for_service(double timeout_s)
{
  return client_->wait_for_service(to_ns(timeout_s));
}

CallResult CallClient::call(std::int64_t api_id, const std::string & parameter,
                            double timeout_s)
{
  if (!client_->service_is_ready() && !wait_for_service(0.0))
  {
    throw std::runtime_error("服务未就绪：" + service_name_);
  }
  auto request = std::make_shared<zotorq_api::srv::Call::Request>();
  request->header.id = next_id_.fetch_add(1);
  request->header.api_id = api_id;
  request->parameter = parameter;

  auto future = client_->async_send_request(request);
  const auto status =
    rclcpp::spin_until_future_complete(node_, future.future, to_ns(timeout_s));
  if (status != rclcpp::FutureReturnCode::SUCCESS)
  {
    client_->remove_pending_request(future);
    throw CallTimeout("api_id " + std::to_string(api_id) + " 在 " +
                      std::to_string(timeout_s) + " s 内无应答");
  }
  std::shared_ptr<zotorq_api::srv::Call::Response> response;
  try
  {
    response = future.get();
  }
  catch (const std::exception & error)
  {
    throw std::runtime_error(std::string("读取应答失败：") + error.what());
  }
  if (!response)
  {
    throw std::runtime_error("应答为空");
  }
  if (response->header.id != request->header.id ||
      response->header.api_id != request->header.api_id)
  {
    throw std::runtime_error("应答与请求不对应");
  }
  return CallResult{response->header.code, response->data};
}
}  // namespace zotorq_sdk
