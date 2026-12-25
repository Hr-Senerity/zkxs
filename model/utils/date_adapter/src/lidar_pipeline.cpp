// Compose only the two selected factories. No component manager or ROS service round trip.
#include <ament_index_cpp/get_resource.hpp>
#include <class_loader/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>

#include <exception>
#include <filesystem>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{
std::string library_for(const std::string & package, const std::string & plugin)
{
  std::string entries, prefix;
  if (ament_index_cpp::get_resource("rclcpp_components", package, entries, &prefix)) {
    std::istringstream lines(entries);
    for (std::string line; std::getline(lines, line); ) {
      if (line.starts_with(plugin + ";") && line.size() > plugin.size() + 1) {
        return (std::filesystem::path(prefix) / line.substr(plugin.size() + 1)).string();
      }
    }
  }
  throw std::runtime_error("Unregistered component " + package + ": " + plugin);
}

using Factory = rclcpp_components::NodeFactory;
using Executor = rclcpp::executors::SingleThreadedExecutor;

rclcpp_components::NodeInstanceWrapper create(
  class_loader::ClassLoader & loader, const std::string & plugin,
  const std::string & name, rclcpp::NodeOptions options)
{
  // Keep the same context and allocator for intra-process UniquePtr delivery.
  options.use_intra_process_comms(true).use_global_arguments(false);
  const auto factory = loader.createInstance<Factory>(
    "rclcpp_components::NodeFactoryTemplate<" + plugin + ">");
  auto instance = factory->create_node_instance(options);
  if (instance.get_node_base_interface()->get_fully_qualified_name() != "/" + name) {
    throw std::runtime_error("Unexpected node name for " + plugin);
  }
  return instance;
}

void run(const std::vector<std::string> & args)
{
  constexpr std::size_t bounds = 6;
  if (args.size() != 8 + bounds && args.size() != 10 + bounds) {
    throw std::invalid_argument(
      "Expected filter_yaml filter_pulse package plugin node driver_yaml raw_topic "
      "[interface imu_topic] six_box_limits");
  }
  const auto & plugin = args[4];
  const auto & name = args[5];
  const std::string filter_plugin = "date_adapter::PointCloudFilterNode";
  // Loaders outlive both nodes and executors, including on partial construction failure.
  class_loader::ClassLoader filter_lib(library_for("date_adapter", filter_plugin));
  class_loader::ClassLoader driver_lib(library_for(args[3], plugin));
  rclcpp::NodeOptions filter_options;
  // Apply the same six validated, model-specific ROS overrides as standalone replay.
  // Keep them private to the filter: the driver must not inherit any of these arguments.
  std::vector<std::string> filter_args{"--ros-args", "--params-file", args[1],
    "-r", "~/output_pulse:=" + args[2]};
  constexpr const char * keys[] = {
    "min_x_m", "max_x_m", "min_y_m", "max_y_m", "min_z_m", "max_z_m"};
  for (std::size_t i = 0; i < bounds; ++i) {
    const auto & limit = args[args.size() - bounds + i];
    if (!limit.starts_with(std::string("box_filter.") + keys[i] + ":=")) {
      throw std::invalid_argument("Missing selected LiDAR Box parameter");
    }
    filter_args.insert(filter_args.end(), {"-p", limit});
  }
  filter_options.arguments(filter_args);
  filter_options.append_parameter_override("topics.input_cloud", args[7]);
  auto filter = create(filter_lib, filter_plugin, "pointcloud_filter", filter_options);

  rclcpp::NodeOptions driver_options;
  driver_options.arguments({"--ros-args", "-r", "__node:=" + name});
  driver_options.append_parameter_override("config_path", args[6]);
  driver_options.append_parameter_override("point_cloud_topic", args[7]);
  if (args.size() == 10 + bounds) {
    driver_options.append_parameter_override("host_interface", args[8]);
    driver_options.append_parameter_override("imu_topic", args[9]);
  }
  auto driver = create(driver_lib, plugin, name, driver_options);

  Executor filter_exec, driver_exec;
  filter_exec.add_node(filter.get_node_base_interface());
  driver_exec.add_node(driver.get_node_base_interface());
  std::exception_ptr error;
  std::thread worker([&]() {
    try {
      filter_exec.spin();
    } catch (...) {
      error = std::current_exception();
      rclcpp::shutdown();
    }
  });
  try {
    // This local pipe acknowledges construction only. Output pulses determine READY.
    std::cout << "AETHER_LIDAR_LOADED" << std::endl;
    driver_exec.spin();
  } catch (...) {
    rclcpp::shutdown();
    worker.join();
    throw;
  }
  worker.join();
  if (error) {
    std::rethrow_exception(error);
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    run(rclcpp::init_and_remove_ros_arguments(argc, argv));
    return 0;
  } catch (const std::exception & e) {
    std::cerr << "LiDAR pipeline failed: " << e.what() << std::endl;
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
}
