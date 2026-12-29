/*
 * OpenVINS: An Open Platform for Visual-Inertial Research
 * Copyright (C) 2018-2023 Patrick Geneva
 * Copyright (C) 2018-2023 Guoquan Huang
 * Copyright (C) 2018-2023 OpenVINS Contributors
 * Copyright (C) 2018-2019 Kevin Eckenhoff
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 * Modified for Xingji VIO, 2026-12-29. See NOTICE.md for provenance.
 */

#include "xingji/support/console_language.hpp"
#include "xingji/pipeline/fusion_engine.hpp"
#include "xingji/ros2/ros_bridge.hpp"
#include "xingji/ros2/ordered_console.hpp"
#include <rclcpp/rclcpp.hpp>
#include <cstdio>
#include <memory>
#include <stdexcept>

namespace {
using xingji::fusion::FusionEngine;
using xingji::fusion::PipelineConfig;
using xingji::fusion::RosBridge;
using xingji::sensing::ConfigReader;

PipelineConfig load_pipeline(const std::shared_ptr<ConfigReader>& reader) {
    std::string level = "DEBUG";
    reader->parse_config("verbosity", level);
    xingji::sensing::Logger::set_level(level);

    PipelineConfig settings;
    settings.print_and_load(reader);
    return settings;
}

void configure_processing(PipelineConfig& settings, bool ordered) {
    if (ordered && settings.state_options.num_cameras != 2)
        throw std::invalid_argument("ordered_stereo requires two cameras");
    settings.use_multi_threading_subs = !ordered;
    if (!ordered && settings.stereo_local_pose)
        throw std::invalid_argument("stereo_local_pose requires ordered_stereo for corrected odometry");
}

void run_node(std::string path) {
    rclcpp::NodeOptions options;
    options.allow_undeclared_parameters(true);
    options.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<rclcpp::Node>("xingji_node", "/xingji", options);
    node->get_parameter("config_path", path);
    auto reader = std::make_shared<ConfigReader>(path);
    reader->set_node(node);
    auto settings = load_pipeline(reader);
    bool ordered = false;
    node->get_parameter_or("ordered_stereo", ordered, settings.stereo_local_pose);
    configure_processing(settings, ordered);
    if (ordered)
        xingji::fusion::configure_ordered_console();

    auto engine = std::make_shared<FusionEngine>(settings);
    auto bridge = std::make_shared<RosBridge>(node, engine, ordered);
    bridge->setup_subscribers(reader);
    if (!reader->successful())
        throw std::runtime_error("Invalid Xingji VIO configuration: " + path);

    // Independent callback groups for the image pair and the IMU. The
    // ordered worker remains the only writer of estimator state.
    {
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, ordered ? 2 : 0);
        executor.add_node(node);
        executor.spin();
    }
    bridge->stop_ordered();
}
} // namespace

int main(int argc, char** argv) {
    if (xingji::sensing::chinese_console())
        std::setvbuf(stdout, nullptr, _IOLBF, 0);
    try {
        rclcpp::init(argc, argv);
        run_node(argc > 1 && argv[1][0] != '-' ? argv[1] : "unset_path_to_config.yaml");
    } catch (const std::exception& error) {
        std::fprintf(stderr, "Xingji VIO: %s\n", error.what());
        if (rclcpp::ok())
            rclcpp::shutdown();
        return EXIT_FAILURE;
    }
    if (rclcpp::ok())
        rclcpp::shutdown();
    return EXIT_SUCCESS;
}
