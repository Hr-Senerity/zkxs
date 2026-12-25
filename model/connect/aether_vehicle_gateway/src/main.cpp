#include "aether_vehicle_gateway/api.hpp"
#include "aether_vehicle_gateway/server.hpp"

#include <stdexcept>
#include <sys/stat.h>

int main(int argc, char ** argv)
{
  using namespace aether_vehicle_gateway;
  umask(0077);
  rclcpp::init(argc, argv);
  auto ros = std::make_shared<RosAdapter>();
  try {
    const auto id = ros->declare_parameter("vehicle_id", std::string("aether-001"));
    const auto name = ros->declare_parameter("vehicle_name", std::string("Aether"));
    const auto directory = std::filesystem::path(ros->declare_parameter("identity_directory",
          std::string("/workspace/aether/maps/vehicle_gateway")));
    const auto addresses = ros->declare_parameter("bind_addresses",
        std::vector<std::string>{"127.0.0.1"});
    const auto interfaces = ros->declare_parameter("bind_interfaces", std::vector<std::string>{});
    const auto automatic = ros->declare_parameter("auto_bind_ipv4", false);
    const auto discovery = ros->declare_parameter("discovery_status", false);
    const auto port = ros->declare_parameter("port", std::int64_t(8443));
    if (port < 1024 || port > 65535 || !directory.is_absolute()) {
      throw std::invalid_argument("An absolute identity directory and unprivileged TCP port are required");
    }
    Api api(*ros, directory, id, name, tls_fingerprint(directory / "certificate.pem"));
    Server server(api, addresses, static_cast<std::uint16_t>(port), directory, interfaces,
      automatic, discovery);
    RCLCPP_INFO(ros->get_logger(), "V1 HTTPS/WSS gateway listening on TCP port %ld", static_cast<long>(port));
    rclcpp::spin(ros);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(ros->get_logger(), "Gateway unavailable: %s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
