#include "output_pulse.hpp"
#include "date_adapter/airy_imu_adapter.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "date_adapter/conversions.hpp"

namespace date_adapter
{
namespace
{

using sensor_msgs::msg::Imu;
using Vector = std::array<double, 3>;
using Matrix = std::array<double, 9>;

constexpr char kEnabled[] = "calibration.enabled";
constexpr char kScale[] = "calibration.linear_acceleration_scale";
constexpr char kBias[] = "calibration.angular_velocity_bias_rad_s";
constexpr char kRotation[] = "calibration.rotation_xyzw";

Matrix rotation_matrix(const std::vector<double> & values)
{
  if (values.size() != 4) {
    throw std::invalid_argument("calibration.rotation_xyzw must contain exactly four values");
  }
  std::array<double, 4> quaternion{};
  std::copy(values.begin(), values.end(), quaternion.begin());
  Matrix rotation{};
  for (std::size_t axis = 0; axis < 3; ++axis) {
    Vector basis{};
    basis[axis] = 1.0;
    const auto column = rotate_vector_xyzw(basis, quaternion);
    for (std::size_t row = 0; row < 3; ++row) {
      rotation[row * 3 + axis] = column[row];
    }
  }
  return rotation;
}

Vector rotate(const Matrix & rotation, const geometry_msgs::msg::Vector3 & value)
{
  Vector result{};
  for (std::size_t row = 0; row < 3; ++row) {
    result[row] = rotation[row * 3] * value.x +
      rotation[row * 3 + 1] * value.y + rotation[row * 3 + 2] * value.z;
  }
  return result;
}

Matrix rotate_covariance(const Matrix & covariance, const Matrix & rotation, double scale)
{
  Matrix result{};
  if (covariance[0] == -1.0) {
    result[0] = -1.0;
    return result;
  }
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t col = 0; col < 3; ++col) {
      for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
          result[row * 3 + col] += rotation[row * 3 + i] * covariance[i * 3 + j] *
            rotation[col * 3 + j] * scale * scale;
        }
      }
    }
  }
  return result;
}

struct Calibration
{
  bool enabled = true;
  double scale = 1.0;
  Vector bias{};
  Matrix rotation{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
};

class AiryImuAdapterNode : public rclcpp::Node
{
public:
  explicit AiryImuAdapterNode(bool buffered)
  : Node("airy_imu_adapter"), buffered_(buffered)
  {
    rcl_interfaces::msg::ParameterDescriptor startup_only;
    startup_only.read_only = true;
    const auto input = declare_parameter<std::string>(
      "topics.input_imu", "/rslidar_imu_data", startup_only);
    const auto output = declare_parameter<std::string>(
      "topics.output_imu", "/rslidar_imu_data_corrected", startup_only);
    const auto legacy_output = buffered_ ? declare_parameter<std::string>(
      "topics.legacy_output_imu", "", startup_only) : "";
    output_frame_ = declare_parameter<std::string>("frames.output_imu", "rslidar", startup_only);
    drop_non_increasing_ = declare_parameter(
      "timestamp_checks.drop_non_increasing", false, startup_only);
    declare_parameter(kEnabled, true);
    declare_parameter(kScale, 1.0);
    declare_parameter<std::vector<double>>(kBias, {0.0, 0.0, 0.0});
    declare_parameter<std::vector<double>>(kRotation, {0.0, 0.0, 0.0, 1.0});
    calibration_ = proposed_calibration(get_parameters({kEnabled, kScale, kBias, kRotation}));

    validate_parameters_ = add_on_set_parameters_callback([this](const auto & changes) {
      rcl_interfaces::msg::SetParametersResult result;
      try {
        proposed_calibration(changes);
        result.successful = true;
      } catch (const std::exception & error) {
        result.reason = error.what();
      }
      return result;
    });
    commit_parameters_ = add_post_set_parameters_callback([this](const auto & changes) {
      calibration_ = proposed_calibration(changes);
    });

    const auto qos = rclcpp::SensorDataQoS();
    auto input_qos = qos;
    if (buffered_) {
      input_qos.keep_last(100);
    }
    publisher_ = create_publisher<Imu>(output, qos);
    if (!legacy_output.empty() && legacy_output != output) {
      legacy_publisher_ = create_publisher<Imu>(legacy_output, qos);
    }
    // The standard parameter services and this subscription use the default callback group.
    subscription_ = create_subscription<Imu>(
      input, input_qos, [this](Imu::UniquePtr message) { on_imu(std::move(message)); });
    RCLCPP_INFO(get_logger(), "Airy IMU: %s -> %s", input.c_str(), output.c_str());
  }

private:
  Calibration proposed_calibration(const std::vector<rclcpp::Parameter> & changes) const
  {
    auto candidate = calibration_;
    for (const auto & parameter : changes) {
      const auto & name = parameter.get_name();
      if (name == kEnabled) {
        candidate.enabled = parameter.as_bool();
      } else if (name == kScale) {
        candidate.scale = parameter.as_double();
      } else if (name == kBias) {
        const auto & bias = parameter.as_double_array();
        if (bias.size() != candidate.bias.size() ||
          !std::all_of(bias.begin(), bias.end(), [](double value) {return std::isfinite(value);}))
        {
          throw std::invalid_argument("calibration.angular_velocity_bias_rad_s requires three finite values");
        }
        std::copy(bias.begin(), bias.end(), candidate.bias.begin());
      } else if (name == kRotation) {
        candidate.rotation = rotation_matrix(parameter.as_double_array());
      }
    }
    if (!std::isfinite(candidate.scale) || candidate.scale <= 0.0) {
      throw std::invalid_argument("calibration.linear_acceleration_scale must be finite and positive");
    }
    return candidate;
  }

  void on_imu(Imu::UniquePtr message)
  {
    if (drop_non_increasing_) {
      const auto stamp = rclcpp::Time(message->header.stamp).nanoseconds();
      if (has_last_stamp_ && stamp <= last_stamp_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Dropping non-increasing IMU stamp");
        return;
      }
      has_last_stamp_ = true;
      last_stamp_ = stamp;
    }

    const auto & calibration = calibration_;
    if (calibration.enabled) {
      const auto linear = rotate(calibration.rotation, message->linear_acceleration);
      const auto angular = rotate(calibration.rotation, message->angular_velocity);
      message->header.frame_id = output_frame_;
      message->orientation = geometry_msgs::msg::Quaternion();
      message->orientation.w = 1.0;
      if (buffered_) {
        message->orientation_covariance.fill(0.0);
        message->angular_velocity_covariance = rotate_covariance(
          message->angular_velocity_covariance, calibration.rotation, 1.0);
        message->linear_acceleration_covariance = rotate_covariance(
          message->linear_acceleration_covariance, calibration.rotation, calibration.scale);
      }
      message->orientation_covariance[0] = -1.0;
      message->linear_acceleration.x = linear[0] * calibration.scale;
      message->linear_acceleration.y = linear[1] * calibration.scale;
      message->linear_acceleration.z = linear[2] * calibration.scale;
      message->angular_velocity.x = angular[0] - calibration.bias[0];
      message->angular_velocity.y = angular[1] - calibration.bias[1];
      message->angular_velocity.z = angular[2] - calibration.bias[2];
    }

    auto legacy_message = legacy_publisher_ ? std::make_unique<Imu>(*message) : nullptr;
    const auto output_stamp = message->header.stamp;
    publisher_->publish(std::move(message));
    pulse_.sent(output_stamp);
    if (legacy_message) {
      legacy_publisher_->publish(std::move(legacy_message));
    }
  }

  const bool buffered_;
  Calibration calibration_;
  std::string output_frame_;
  bool drop_non_increasing_ = false;
  bool has_last_stamp_ = false;
  std::int64_t last_stamp_ = 0;
  OnSetParametersCallbackHandle::SharedPtr validate_parameters_;
  PostSetParametersCallbackHandle::SharedPtr commit_parameters_;
  OutputPulse pulse_{*this};
  rclcpp::Publisher<Imu>::SharedPtr publisher_;
  rclcpp::Publisher<Imu>::SharedPtr legacy_publisher_;
  rclcpp::Subscription<Imu>::SharedPtr subscription_;
};

}  // namespace

int run_airy_imu_adapter(int argc, char ** argv, bool buffered)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<AiryImuAdapterNode>(buffered));
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("airy_imu_adapter"), "%s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}

}  // namespace date_adapter
