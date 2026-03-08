#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "builtin_interfaces/msg/time.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tum_dataset_tools/node_config.hpp"

namespace
{

struct StreamStats
{
    bool has_header = false;
    bool has_wall = false;
    rclcpp::Time last_header{0, 0, RCL_ROS_TIME};
    std::chrono::steady_clock::time_point last_wall{};
    double min_wall_delta = std::numeric_limits<double>::infinity();
    double max_wall_delta = 0.0;
    double sum_wall_delta = 0.0;
    std::size_t wall_delta_count = 0;
    std::size_t burst_count = 0;
    std::size_t stall_count = 0;
};

double stamp_gap_sec(const builtin_interfaces::msg::Time& left,
                     const rclcpp::Time& right) {
    return std::abs((rclcpp::Time(left, RCL_ROS_TIME) - right).seconds());
}

class TumFeedInspectorNode : public rclcpp::Node
{
public:
    TumFeedInspectorNode()
        : Node("tum_feed_inspector"),
          max_rgb_depth_diff_(0.0),
          max_rgb_rgb_info_diff_(0.0),
          max_depth_depth_info_diff_(0.0),
          rgb_depth_samples_(0),
          rgb_rgb_info_samples_(0),
          depth_depth_info_samples_(0) {
        config_ = tum_dataset_tools::declare_config<
            tum_dataset_tools::InspectorConfig>(*this);
        tum_dataset_tools::validate_config(config_);

        auto qos = rclcpp::QoS(rclcpp::KeepLast(config_.queue_depth))
                       .reliable()
                       .durability_volatile();
        rgb_sub_ = create_subscription<sensor_msgs::msg::Image>(
            "/tum/rgb/image", qos,
            [this](const sensor_msgs::msg::Image::SharedPtr msg) {
                on_rgb(msg);
            });
        depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
            "/tum/depth/image", qos,
            [this](const sensor_msgs::msg::Image::SharedPtr msg) {
                on_depth(msg);
            });
        rgb_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
            "/tum/rgb/camera_info", qos,
            [this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
                on_rgb_camera_info(msg);
            });
        depth_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
            "/tum/depth/camera_info", qos,
            [this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
                on_depth_camera_info(msg);
            });

        summary_timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::duration<double>(config_.summary_period_sec)),
            [this]() { print_summary(); });
    }

    ~TumFeedInspectorNode() override { print_summary(); }

private:
    void update_stream_stats(
        StreamStats& stats, const builtin_interfaces::msg::Time& header_stamp) {
        const auto now = std::chrono::steady_clock::now();
        if (stats.has_wall) {
            const double delta =
                std::chrono::duration<double>(now - stats.last_wall).count();
            stats.min_wall_delta = std::min(stats.min_wall_delta, delta);
            stats.max_wall_delta = std::max(stats.max_wall_delta, delta);
            stats.sum_wall_delta += delta;
            ++stats.wall_delta_count;
            if (delta < config_.burst_threshold_sec) {
                ++stats.burst_count;
            }
            if (delta > config_.stall_threshold_sec) {
                ++stats.stall_count;
            }
        }
        stats.last_wall = now;
        stats.has_wall = true;
        stats.last_header = rclcpp::Time(header_stamp, RCL_ROS_TIME);
        stats.has_header = true;
    }

    void on_rgb(const sensor_msgs::msg::Image::SharedPtr msg) {
        update_stream_stats(rgb_stats_, msg->header.stamp);
        if (depth_stats_.has_header) {
            const double diff =
                stamp_gap_sec(msg->header.stamp, depth_stats_.last_header);
            if (diff <= config_.max_pairing_gap_sec) {
                max_rgb_depth_diff_ = std::max(max_rgb_depth_diff_, diff);
                ++rgb_depth_samples_;
            }
        }
        if (rgb_info_stats_.has_header) {
            const double diff =
                stamp_gap_sec(msg->header.stamp, rgb_info_stats_.last_header);
            if (diff <= config_.max_pairing_gap_sec) {
                max_rgb_rgb_info_diff_ = std::max(max_rgb_rgb_info_diff_, diff);
                ++rgb_rgb_info_samples_;
            }
        }
    }

    void on_depth(const sensor_msgs::msg::Image::SharedPtr msg) {
        update_stream_stats(depth_stats_, msg->header.stamp);
        if (rgb_stats_.has_header) {
            const double diff =
                stamp_gap_sec(msg->header.stamp, rgb_stats_.last_header);
            if (diff <= config_.max_pairing_gap_sec) {
                max_rgb_depth_diff_ = std::max(max_rgb_depth_diff_, diff);
                ++rgb_depth_samples_;
            }
        }
        if (depth_info_stats_.has_header) {
            const double diff =
                stamp_gap_sec(msg->header.stamp, depth_info_stats_.last_header);
            if (diff <= config_.max_pairing_gap_sec) {
                max_depth_depth_info_diff_ =
                    std::max(max_depth_depth_info_diff_, diff);
                ++depth_depth_info_samples_;
            }
        }
    }

    void on_rgb_camera_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        update_stream_stats(rgb_info_stats_, msg->header.stamp);
        if (rgb_stats_.has_header) {
            const double diff =
                stamp_gap_sec(msg->header.stamp, rgb_stats_.last_header);
            if (diff <= config_.max_pairing_gap_sec) {
                max_rgb_rgb_info_diff_ = std::max(max_rgb_rgb_info_diff_, diff);
                ++rgb_rgb_info_samples_;
            }
        }
    }

    void on_depth_camera_info(
        const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        update_stream_stats(depth_info_stats_, msg->header.stamp);
        if (depth_stats_.has_header) {
            const double diff =
                stamp_gap_sec(msg->header.stamp, depth_stats_.last_header);
            if (diff <= config_.max_pairing_gap_sec) {
                max_depth_depth_info_diff_ =
                    std::max(max_depth_depth_info_diff_, diff);
                ++depth_depth_info_samples_;
            }
        }
    }

    void print_stream_summary(const char* name,
                              const StreamStats& stats) const {
        if (stats.wall_delta_count == 0) {
            RCLCPP_INFO(get_logger(), "%s: not enough samples yet", name);
            return;
        }
        const double mean =
            stats.sum_wall_delta / static_cast<double>(stats.wall_delta_count);
        RCLCPP_INFO(
            get_logger(),
            "%s: wall_delta mean=%.6fs min=%.6fs max=%.6fs burst=%zu stall=%zu",
            name, mean, stats.min_wall_delta, stats.max_wall_delta,
            stats.burst_count, stats.stall_count);
    }

    void print_summary() {
        RCLCPP_INFO(get_logger(), "feed inspector summary:");
        print_stream_summary("rgb", rgb_stats_);
        print_stream_summary("depth", depth_stats_);
        print_stream_summary("rgb_camera_info", rgb_info_stats_);
        print_stream_summary("depth_camera_info", depth_info_stats_);
        RCLCPP_INFO(get_logger(),
                    "stamp diff max: rgb-depth=%.6fs rgb-rgb_info=%.6fs "
                    "depth-depth_info=%.6fs",
                    max_rgb_depth_diff_, max_rgb_rgb_info_diff_,
                    max_depth_depth_info_diff_);
        RCLCPP_INFO(
            get_logger(),
            "samples: rgb-depth=%zu rgb-rgb_info=%zu depth-depth_info=%zu",
            rgb_depth_samples_, rgb_rgb_info_samples_,
            depth_depth_info_samples_);
    }

    tum_dataset_tools::InspectorConfig config_;

    StreamStats rgb_stats_;
    StreamStats depth_stats_;
    StreamStats rgb_info_stats_;
    StreamStats depth_info_stats_;
    double max_rgb_depth_diff_;
    double max_rgb_rgb_info_diff_;
    double max_depth_depth_info_diff_;
    std::size_t rgb_depth_samples_;
    std::size_t rgb_rgb_info_samples_;
    std::size_t depth_depth_info_samples_;

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr rgb_info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr
        depth_info_sub_;
    rclcpp::TimerBase::SharedPtr summary_timer_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TumFeedInspectorNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
