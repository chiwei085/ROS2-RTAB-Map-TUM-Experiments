#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tum_dataset_tools/node_config.hpp"
#include "tum_dataset_tools/tum_dataset.hpp"

namespace
{

constexpr double kFx = 517.3;
constexpr double kFy = 516.5;
constexpr double kCx = 318.6;
constexpr double kCy = 255.3;

class TumXyzFeedNode : public rclcpp::Node
{
public:
    TumXyzFeedNode()
        : Node("tum_xyz_feed"),
          frame_index_(0),
          started_(false),
          finished_(false),
          initial_clock_published_(false) {
        config_ =
            tum_dataset_tools::declare_config<tum_dataset_tools::FeedConfig>(
                *this);
        tum_dataset_tools::validate_config(config_);

        load_pairs();

        auto image_qos =
            rclcpp::QoS(rclcpp::KeepLast(config_.image_queue_depth))
                .reliable()
                .durability_volatile();
        auto clock_qos =
            rclcpp::QoS(rclcpp::KeepLast(config_.clock_queue_depth))
                .reliable()
                .durability_volatile();

        rgb_pub_ = create_publisher<sensor_msgs::msg::Image>("/tum/rgb/image",
                                                             image_qos);
        rgb_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(
            "/tum/rgb/camera_info", image_qos);
        depth_pub_ = create_publisher<sensor_msgs::msg::Image>(
            "/tum/depth/image", image_qos);
        depth_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(
            "/tum/depth/camera_info", image_qos);
        clock_pub_ =
            create_publisher<rosgraph_msgs::msg::Clock>("/clock", clock_qos);

        const auto timer_period =
            std::chrono::duration<double>(1.0 / config_.clock_publish_hz);
        tick_timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
            [this]() { tick(); });
        node_start_ = std::chrono::steady_clock::now();

        RCLCPP_INFO(get_logger(),
                    "Loaded %zu synchronized RGB/depth pairs from %s",
                    pairs_.size(), config_.dataset_path.c_str());
    }

private:
    void load_pairs() {
        const auto rgb_entries = tum_dataset_tools::parse_index_file(
            config_.dataset_path + "/rgb.txt");
        const auto depth_entries = tum_dataset_tools::parse_index_file(
            config_.dataset_path + "/depth.txt");
        pairs_ = tum_dataset_tools::associate_frames(rgb_entries, depth_entries,
                                                     config_.max_diff);
        if (pairs_.empty()) {
            throw std::runtime_error("No synchronized RGB/depth pairs found.");
        }
        first_stamp_ = pairs_.front().rgb.timestamp;
        last_stamp_ = pairs_.back().rgb.timestamp;
    }

    rclcpp::Time dataset_stamp_to_ros(double dataset_stamp) const {
        const double relative = std::max(0.0, dataset_stamp - first_stamp_);
        return rclcpp::Time(tum_dataset_tools::to_sec(relative),
                            tum_dataset_tools::to_nanosec(relative),
                            RCL_ROS_TIME);
    }

    sensor_msgs::msg::CameraInfo make_camera_info(const rclcpp::Time& stamp,
                                                  const std::string& frame_id,
                                                  std::uint32_t width,
                                                  std::uint32_t height) const {
        sensor_msgs::msg::CameraInfo msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = frame_id;
        msg.width = width;
        msg.height = height;
        msg.distortion_model = "plumb_bob";
        msg.d = {0.0, 0.0, 0.0, 0.0, 0.0};
        msg.k = {kFx, 0.0, kCx, 0.0, kFy, kCy, 0.0, 0.0, 1.0};
        msg.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        msg.p = {kFx, 0.0, kCx, 0.0, 0.0, kFy, kCy, 0.0, 0.0, 0.0, 1.0, 0.0};
        return msg;
    }

    void publish_clock(const rclcpp::Time& stamp) {
        if (initial_clock_published_ && stamp < last_clock_stamp_) {
            return;
        }
        rosgraph_msgs::msg::Clock msg;
        msg.clock = stamp;
        clock_pub_->publish(msg);
        last_clock_stamp_ = stamp;
        initial_clock_published_ = true;
    }

    void publish_triplet(const tum_dataset_tools::FramePair& pair) {
        const auto rgb_path =
            config_.dataset_path + "/" + pair.rgb.relative_path;
        const auto depth_path =
            config_.dataset_path + "/" + pair.depth.relative_path;

        auto rgb_img = cv::imread(rgb_path, cv::IMREAD_COLOR);
        auto depth_img = cv::imread(depth_path, cv::IMREAD_UNCHANGED);
        if (rgb_img.empty() || depth_img.empty()) {
            throw std::runtime_error("Failed to load frame: " + rgb_path +
                                     " or " + depth_path);
        }

        cv::cvtColor(rgb_img, rgb_img, cv::COLOR_BGR2RGB);
        const auto stamp = dataset_stamp_to_ros(pair.rgb.timestamp);

        sensor_msgs::msg::Image rgb_msg;
        rgb_msg.header.stamp = stamp;
        rgb_msg.header.frame_id = config_.rgb_frame_id;
        rgb_msg.height = static_cast<std::uint32_t>(rgb_img.rows);
        rgb_msg.width = static_cast<std::uint32_t>(rgb_img.cols);
        rgb_msg.encoding = "rgb8";
        rgb_msg.is_bigendian = false;
        rgb_msg.step =
            static_cast<sensor_msgs::msg::Image::_step_type>(rgb_img.cols * 3);
        rgb_msg.data.assign(
            rgb_img.data, rgb_img.data + rgb_img.total() * rgb_img.elemSize());

        sensor_msgs::msg::Image depth_msg;
        depth_msg.header.stamp = stamp;
        depth_msg.header.frame_id = config_.depth_frame_id;
        depth_msg.height = static_cast<std::uint32_t>(depth_img.rows);
        depth_msg.width = static_cast<std::uint32_t>(depth_img.cols);
        depth_msg.encoding = "16UC1";
        depth_msg.is_bigendian = false;
        depth_msg.step = static_cast<sensor_msgs::msg::Image::_step_type>(
            depth_img.cols * 2);
        depth_msg.data.assign(
            depth_img.data,
            depth_img.data + depth_img.total() * depth_img.elemSize());

        auto rgb_info = make_camera_info(stamp, config_.rgb_frame_id,
                                         rgb_msg.width, rgb_msg.height);
        auto depth_info = make_camera_info(stamp, config_.depth_frame_id,
                                           depth_msg.width, depth_msg.height);

        publish_clock(stamp);
        rgb_pub_->publish(rgb_msg);
        depth_pub_->publish(depth_msg);
        rgb_info_pub_->publish(rgb_info);
        depth_info_pub_->publish(depth_info);
    }

    void tick() {
        if (finished_) {
            return;
        }

        if (!started_) {
            const auto since_start =
                std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                              node_start_)
                    .count();
            if (!initial_clock_published_) {
                publish_clock(rclcpp::Time(0, 0, RCL_ROS_TIME));
            }
            if (since_start < config_.start_delay_sec) {
                return;
            }
            steady_start_ = std::chrono::steady_clock::now();
            started_ = true;
            publish_clock(dataset_stamp_to_ros(first_stamp_));
            return;
        }

        const auto elapsed =
            std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                          steady_start_)
                .count();
        const double simulated_dataset_stamp =
            first_stamp_ + elapsed * config_.rate;

        while (frame_index_ < pairs_.size() &&
               pairs_[frame_index_].rgb.timestamp <= simulated_dataset_stamp) {
            publish_triplet(pairs_[frame_index_]);
            ++frame_index_;
        }

        if (frame_index_ >= pairs_.size()) {
            finished_ = true;
            publish_clock(dataset_stamp_to_ros(last_stamp_));
            tick_timer_->cancel();
            RCLCPP_INFO(get_logger(),
                        "Finished replay after publishing %zu frame triplets.",
                        pairs_.size());
            rclcpp::shutdown();
            return;
        }

        publish_clock(dataset_stamp_to_ros(simulated_dataset_stamp));
    }

    tum_dataset_tools::FeedConfig config_;

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rgb_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr rgb_info_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_pub_;
    rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
    rclcpp::TimerBase::SharedPtr tick_timer_;

    std::vector<tum_dataset_tools::FramePair> pairs_;
    std::size_t frame_index_;
    double first_stamp_;
    double last_stamp_;
    std::chrono::steady_clock::time_point node_start_;
    std::chrono::steady_clock::time_point steady_start_;
    bool started_;
    bool finished_;
    bool initial_clock_published_;
    rclcpp::Time last_clock_stamp_{0, 0, RCL_ROS_TIME};
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<TumXyzFeedNode>();
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        executor.spin();
    }
    catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("tum_xyz_feed"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
