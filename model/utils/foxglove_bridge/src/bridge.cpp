#include "foxglove_bridge/bridge.hpp"
#include "foxglove_bridge/message_definition_cache.hpp"

#include <foxglove/channel.hpp>
#include <foxglove/connection_graph.hpp>
#include <foxglove/websocket.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace foxglove_bridge {
namespace {

using namespace std::chrono_literals;
constexpr std::array topics{
  "/camera/color/image_raw/compressed",
  "/lidar/points_filtered", "/lidar_odometry/deskewed_scan_points",
  "/lidar/imu", "/state_estimation/pose",
  "/plan", "/local_plan", "/global_costmap/costmap", "/local_costmap/costmap",
  "/odom", "/track_sdk/imu", "/map", "/tf", "/tf_static", "/diagnostics"
};

using Endpoints = std::vector<rclcpp::TopicEndpointInfo>;

std::vector<std::string> node_ids(const Endpoints & endpoints)
{
  std::set<std::string> names;
  for (const auto & e : endpoints) {
    const auto & ns = e.node_namespace();
    names.insert((ns == "/" ? "" : ns) + "/" + e.node_name());
  }
  return {names.begin(), names.end()};
}

using Message = std::shared_ptr<const rclcpp::SerializedMessage>;
using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
struct Sample {
  Message message;
  uint64_t stamp;
};
using Cache = std::map<Gid, Sample>;
struct Requests {
  std::mutex mutex;
  std::set<std::pair<uint64_t, uint64_t>> pending;
};

struct Channel {
  std::string type;
  std::shared_ptr<foxglove::RawChannel> stream;
  rclcpp::GenericSubscription::SharedPtr reader;
  bool durable;
  bool reliable;
  std::shared_ptr<Cache> cache = std::make_shared<Cache>();
};

// All ROS and channel changes run on a single executor. SDK callbacks may
// execute under SDK locks and must not call ROS, the graph or a channel.
class Bridge final : public rclcpp::Node {
public:
  Bridge()
  : Node("foxglove_bridge", rclcpp::NodeOptions().use_global_arguments(false)
      .start_parameter_services(false).start_parameter_event_publisher(false)
      .enable_rosout(false))
  {
    foxglove::WebSocketServerOptions options;
    options.context = context_;
    options.host = "127.0.0.1";
    options.port = 8765;
    options.name = "Aether read-only";
    options.server_info = std::map<std::string, std::string>{{"ROS_DISTRO", "jazzy"}};
    options.capabilities = foxglove::WebSocketServerCapabilities::ConnectionGraph;
    options.supported_encodings = {"cdr"};
    options.message_backlog_size = 32;
    options.callbacks.onConnectionGraphSubscribe = [flag = graph_] { *flag = true; };
    options.callbacks.onConnectionGraphUnsubscribe = [flag = graph_] { *flag = false; };
    options.callbacks.onSubscribe = [queue = requests_](uint64_t id, const foxglove::ClientMetadata & client) {
      if (!client.sink_id) return;
      std::lock_guard lock(queue->mutex);
      queue->pending.emplace(id, *client.sink_id);
    };
    auto server = foxglove::WebSocketServer::create(std::move(options));
    if (!server) throw std::runtime_error("Cannot open read-only loopback bridge");
    server_ = std::make_unique<foxglove::WebSocketServer>(std::move(server.value()));
    timer_ = create_wall_timer(100ms, [this] { reconcile(); });
  }

private:
  void update_graph()
  {
    foxglove::ConnectionGraph graph;
    const bool report = graph_->load();
    for (const auto * topic : topics) {
      auto pubs = get_publishers_info_by_topic(topic);
      if (report) {
        auto subs = get_subscriptions_info_by_topic(topic);
        if (!pubs.empty()) graph.setPublishedTopic(topic, node_ids(pubs));
        if (!subs.empty()) graph.setSubscribedTopic(topic, node_ids(subs));
      }
      auto current = channels_.find(topic);
      const bool ambiguous = pubs.empty() || std::any_of(pubs.begin(), pubs.end(),
        [&](const auto & p) { return p.topic_type() != pubs.front().topic_type(); });
      const bool durable = !ambiguous && std::all_of(pubs.begin(), pubs.end(),
        [](const auto & p) {
          return p.qos_profile().durability() == rclcpp::DurabilityPolicy::TransientLocal;
        });
      const bool reliable = durable && std::all_of(pubs.begin(), pubs.end(),
        [](const auto & p) {
          return p.qos_profile().reliability() == rclcpp::ReliabilityPolicy::Reliable;
        });
      if (current != channels_.end()) {
        std::erase_if(*current->second.cache, [&](const auto & entry) {
          return std::none_of(pubs.begin(), pubs.end(),
            [&](const auto & pub) { return pub.endpoint_gid() == entry.first; });
        });
        if (!ambiguous && current->second.type == pubs.front().topic_type()) {
          auto & channel = current->second;
          if (channel.durable != durable || channel.reliable != reliable) {
            // Keep client subscriptions and channel IDs while replacing the DDS reader.
            channel.reader.reset();
            channel.cache->clear();
            channel.durable = durable;
            channel.reliable = reliable;
            get_node_base_interface()->get_notify_guard_condition().trigger();
          }
          continue;
        }
        current->second.stream->close();
        channels_.erase(current);
      }
      if (ambiguous) continue;

      const auto & type = pubs.front().topic_type();
      try {
        const auto [format, definition] = cache_.get_full_text(type);
        foxglove::Schema schema{};
        schema.name = type;
        schema.encoding = format == MessageDefinitionFormat::MSG ? "ros2msg" : "ros2idl";
        schema.data = reinterpret_cast<const std::byte *>(definition.data());
        schema.data_len = definition.size();
        auto channel = foxglove::RawChannel::create(topic, "cdr", schema, context_);
        if (!channel) throw std::runtime_error("channel creation failed");
        channels_.emplace(topic, Channel{type,
          std::make_shared<foxglove::RawChannel>(std::move(channel.value())), nullptr, durable, reliable});
      } catch (const std::exception & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "%s: %s", topic, e.what());
      }
    }
    if (report) server_->publishConnectionGraph(graph);
  }

  void reconcile()
  {
    // This timer also runs when publishers are silent. Never wait for a
    // sensor frame to notice a dropped or unsubscribed WebSocket client.
    decltype(requests_->pending) pending;
    {
      std::lock_guard lock(requests_->mutex);
      pending.swap(requests_->pending);
    }
    const auto clients = server_->clientCount();
    if (!clients) {
      for (auto & [_, channel] : channels_) channel.stream->close();
      if (!channels_.empty()) {
        channels_.clear();
        get_node_base_interface()->get_notify_guard_condition().trigger();
      }
      refresh_ = {};
      return;
    }
    auto now = std::chrono::steady_clock::now();
    if (now >= refresh_) {
      update_graph();
      refresh_ = now + 500ms;
    }
    for (auto & [topic, channel] : channels_) {
      if (!channel.stream->hasSinks()) {
        if (channel.reader) {
          channel.reader.reset();
          channel.cache->clear();
          get_node_base_interface()->get_notify_guard_condition().trigger();
        }
      } else if (!channel.reader) {
        auto qos = rclcpp::QoS(5);
        if (!channel.reliable) qos.best_effort();
        if (channel.durable) qos.transient_local();
        try {
          channel.reader = create_generic_subscription(topic, channel.type, qos,
            [out = channel.stream, cache = channel.durable ? channel.cache : nullptr](
              Message msg, const rclcpp::MessageInfo & info) {
              const auto & data = msg->get_rcl_serialized_message();
              auto stamp = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count());
              out->log(reinterpret_cast<const std::byte *>(data.buffer), data.buffer_length, stamp);
              if (cache) {
                Gid gid{};
                std::copy_n(info.get_rmw_message_info().publisher_gid.data, gid.size(), gid.begin());
                cache->insert_or_assign(gid, Sample{std::move(msg), stamp});
              }
            });
        } catch (const std::exception & e) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "%s: %s", topic.c_str(), e.what());
        }
      } else if (channel.durable) {
        // A second viewer needs the retained map and each static TF publisher,
        // without creating another DDS reader or replaying to the first viewer.
        for (auto [id, sink] : pending) {
          if (id != channel.stream->id()) continue;
          for (const auto & [_, sample] : *channel.cache) {
            const auto & data = sample.message->get_rcl_serialized_message();
            channel.stream->log(reinterpret_cast<const std::byte *>(data.buffer),
              data.buffer_length, sample.stamp, sink);
          }
        }
      }
    }
  }

  std::shared_ptr<Requests> requests_ = std::make_shared<Requests>();
  foxglove::Context context_ = foxglove::Context::create();
  MessageDefinitionCache cache_;
  std::shared_ptr<std::atomic_bool> graph_ = std::make_shared<std::atomic_bool>(false);
  std::unique_ptr<foxglove::WebSocketServer> server_;
  std::map<std::string, Channel> channels_;
  std::chrono::steady_clock::time_point refresh_{};
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int run()
{
  rclcpp::init(0, nullptr);
  rclcpp::spin(std::make_shared<Bridge>());
  rclcpp::shutdown();
  return 0;
}
}  // namespace foxglove_bridge
