#pragma once

#include <rclcpp/node.hpp>

#include <thread>

namespace livox {

class Mid360sComponent final : public rclcpp::Node {
public:
  explicit Mid360sComponent(const rclcpp::NodeOptions &options);

private:
  std::jthread worker_;
};

}  // namespace livox
