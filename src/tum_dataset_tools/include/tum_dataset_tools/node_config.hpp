#pragma once

#include <stdexcept>
#include <string>
#include <type_traits>

#include "rcl_interfaces/msg/floating_point_range.hpp"
#include "rcl_interfaces/msg/integer_range.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "struct_descriptor.hpp"

namespace tum_dataset_tools
{

struct ParamDescription
{
    const char* text;
};

struct IntRange
{
    int from;
    int to;
};

struct DoubleRange
{
    double from;
    double to;
};

struct FeedConfig
{
    std::string dataset_path;
    double rate = 1.0;
    double max_diff = 0.02;
    double clock_publish_hz = 200.0;
    double start_delay_sec = 2.0;
    int image_queue_depth = 50;
    int clock_queue_depth = 20;
    std::string rgb_frame_id = "openni_rgb_optical_frame";
    std::string depth_frame_id = "openni_depth_optical_frame";
};

struct InspectorConfig
{
    int queue_depth = 100;
    double burst_threshold_sec = 0.005;
    double stall_threshold_sec = 0.20;
    double summary_period_sec = 5.0;
    double max_pairing_gap_sec = 0.05;
};

namespace detail
{

template <typename FieldT>
void apply_parameter_metadata(
    const FieldT& field, rcl_interfaces::msg::ParameterDescriptor& descriptor) {
    rik_sd::with_attr<ParamDescription>(
        field, [&](const auto& attr) { descriptor.description = attr.text; });
    rik_sd::with_attr<IntRange>(field, [&](const auto& range) {
        rcl_interfaces::msg::IntegerRange parameter_range;
        parameter_range.from_value = range.from;
        parameter_range.to_value = range.to;
        parameter_range.step = 1;
        descriptor.integer_range.push_back(parameter_range);
    });
    rik_sd::with_attr<DoubleRange>(field, [&](const auto& range) {
        rcl_interfaces::msg::FloatingPointRange parameter_range;
        parameter_range.from_value = range.from;
        parameter_range.to_value = range.to;
        parameter_range.step = 0.0;
        descriptor.floating_point_range.push_back(parameter_range);
    });
}

template <typename ConfigT>
void validate_declared_ranges(const ConfigT& config) {
    rik_sd::for_each(config, [&](const auto& field, const auto& value) {
        const auto name = std::string(rik_sd::core_field(field).name_sv());
        rik_sd::with_attr<IntRange>(field, [&](const auto& range) {
            using value_t =
                std::remove_cv_t<std::remove_reference_t<decltype(value)>>;
            if constexpr (std::is_integral_v<value_t>) {
                if (value < range.from || value > range.to) {
                    throw std::runtime_error(
                        "Parameter '" + name +
                        "' is outside its declared range.");
                }
            }
        });
        rik_sd::with_attr<DoubleRange>(field, [&](const auto& range) {
            using value_t =
                std::remove_cv_t<std::remove_reference_t<decltype(value)>>;
            if constexpr (std::is_floating_point_v<value_t>) {
                if (value < range.from || value > range.to) {
                    throw std::runtime_error(
                        "Parameter '" + name +
                        "' is outside its declared range.");
                }
            }
        });
    });
}

}  // namespace detail

template <typename ConfigT>
ConfigT declare_config(rclcpp::Node& node) {
    static_assert(rik_sd::has_descriptor_v<ConfigT>,
                  "ConfigT must have a rik_sd descriptor.");

    ConfigT config{};
    rik_sd::for_each(config, [&](const auto& field, auto& value) {
        const auto name = std::string(rik_sd::core_field(field).name_sv());
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        detail::apply_parameter_metadata(field, descriptor);

        using value_t =
            std::remove_cv_t<std::remove_reference_t<decltype(value)>>;
        if constexpr (std::is_same_v<value_t, std::string>) {
            value =
                node.declare_parameter<std::string>(name, value, descriptor);
        }
        else if constexpr (std::is_same_v<value_t, double>) {
            value = node.declare_parameter<double>(name, value, descriptor);
        }
        else if constexpr (std::is_same_v<value_t, int>) {
            value = node.declare_parameter<int>(name, value, descriptor);
        }
        else if constexpr (std::is_same_v<value_t, bool>) {
            value = node.declare_parameter<bool>(name, value, descriptor);
        }
        else {
            static_assert(std::is_same_v<value_t, void>,
                          "Unsupported parameter field type.");
        }
    });
    return config;
}

inline void validate_config(const FeedConfig& config) {
    if (config.dataset_path.empty()) {
        throw std::runtime_error("Parameter 'dataset_path' is required.");
    }
    detail::validate_declared_ranges(config);
}

inline void validate_config(const InspectorConfig& config) {
    detail::validate_declared_ranges(config);
}

}  // namespace tum_dataset_tools

namespace rik_sd
{

template <>
struct descriptor<tum_dataset_tools::FeedConfig>
{
    static constexpr auto fields() {
        return make_descriptor(
            named(&tum_dataset_tools::FeedConfig::dataset_path, "dataset_path",
                  tum_dataset_tools::ParamDescription{
                      "Path to the extracted TUM RGB-D dataset."}),
            named(&tum_dataset_tools::FeedConfig::rate, "rate",
                  tum_dataset_tools::DoubleRange{0.01, 32.0},
                  tum_dataset_tools::ParamDescription{
                      "Replay speed multiplier applied to dataset time."}),
            named(&tum_dataset_tools::FeedConfig::max_diff, "max_diff",
                  tum_dataset_tools::DoubleRange{0.0, 0.5},
                  tum_dataset_tools::ParamDescription{
                      "Maximum RGB/depth timestamp pairing gap in seconds."}),
            named(&tum_dataset_tools::FeedConfig::clock_publish_hz,
                  "clock_publish_hz",
                  tum_dataset_tools::DoubleRange{1.0, 1000.0},
                  tum_dataset_tools::ParamDescription{
                      "Wall-time frequency used to publish /clock."}),
            named(&tum_dataset_tools::FeedConfig::start_delay_sec,
                  "start_delay_sec", tum_dataset_tools::DoubleRange{0.0, 30.0},
                  tum_dataset_tools::ParamDescription{
                      "Startup grace period before replay begins."}),
            named(&tum_dataset_tools::FeedConfig::image_queue_depth,
                  "image_queue_depth", tum_dataset_tools::IntRange{1, 1000},
                  tum_dataset_tools::ParamDescription{
                      "Queue depth for replay image publishers."}),
            named(&tum_dataset_tools::FeedConfig::clock_queue_depth,
                  "clock_queue_depth", tum_dataset_tools::IntRange{1, 1000},
                  tum_dataset_tools::ParamDescription{
                      "Queue depth for the /clock publisher."}),
            named(&tum_dataset_tools::FeedConfig::rgb_frame_id, "rgb_frame_id",
                  tum_dataset_tools::ParamDescription{
                      "Frame id stamped on RGB images and camera info."}),
            named(&tum_dataset_tools::FeedConfig::depth_frame_id,
                  "depth_frame_id",
                  tum_dataset_tools::ParamDescription{
                      "Frame id stamped on depth images and camera info."}));
    }
};

template <>
struct descriptor<tum_dataset_tools::InspectorConfig>
{
    static constexpr auto fields() {
        return make_descriptor(
            named(&tum_dataset_tools::InspectorConfig::queue_depth,
                  "queue_depth", tum_dataset_tools::IntRange{1, 1000},
                  tum_dataset_tools::ParamDescription{
                      "Queue depth for inspector subscriptions."}),
            named(&tum_dataset_tools::InspectorConfig::burst_threshold_sec,
                  "burst_threshold_sec",
                  tum_dataset_tools::DoubleRange{0.0, 1.0},
                  tum_dataset_tools::ParamDescription{
                      "Wall-time gap below this value is counted as a burst."}),
            named(&tum_dataset_tools::InspectorConfig::stall_threshold_sec,
                  "stall_threshold_sec",
                  tum_dataset_tools::DoubleRange{0.0, 10.0},
                  tum_dataset_tools::ParamDescription{
                      "Wall-time gap above this value is counted as a stall."}),
            named(&tum_dataset_tools::InspectorConfig::summary_period_sec,
                  "summary_period_sec",
                  tum_dataset_tools::DoubleRange{0.1, 60.0},
                  tum_dataset_tools::ParamDescription{
                      "Summary print period in wall time seconds."}),
            named(&tum_dataset_tools::InspectorConfig::max_pairing_gap_sec,
                  "max_pairing_gap_sec",
                  tum_dataset_tools::DoubleRange{0.0, 1.0},
                  tum_dataset_tools::ParamDescription{
                      "Maximum stamp gap considered a valid stream pairing."}));
    }
};

}  // namespace rik_sd
