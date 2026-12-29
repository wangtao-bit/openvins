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
#include "xingji/ros2/ros_bridge.hpp"
#include <iomanip>
#include "xingji/tracking/optical_flow_tracker.hpp"

#include "xingji/pipeline/fusion_engine.hpp"
#include "xingji/ros2/ros_conversions.hpp"
#include "xingji/simulation/simulator.hpp"
#include "xingji/filter/imu_integrator.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"
#include "xingji/simulation/dataset_reader.hpp"
#include "xingji/diagnostics/logger.hpp"
#include "xingji/diagnostics/frame_console.hpp"
#include "xingji/ros2/drift_console.hpp"
#include <cstdlib>
#include "xingji/model/samples.hpp"

using namespace xingji::sensing;
using namespace xingji::model;
using namespace xingji::fusion;

namespace {
using FeaturePixels = std::unordered_map<size_t, cv::Point>;

cv::Mat render_preview(const TrackPreview& frame, std::map<size_t, FeaturePixels>& previous) {
    std::vector<cv::Mat> views;
    int width = 0, height = 0;
    for (const auto& eye : frame.images) {
        const auto id = eye.first;
        const cv::Mat& image = eye.second;
        if (image.empty())
            continue;
        const double scale = std::min(1.0, 480.0 / image.cols);
        cv::Mat small, view;
        cv::resize(image, small, {}, scale, scale, cv::INTER_AREA);
        cv::cvtColor(small, view, cv::COLOR_GRAY2BGR);
        const auto& points = frame.points.at(id);
        const auto& ids = frame.ids.at(id);
        auto& last = previous[id];
        FeaturePixels current;
        for (size_t i = 0; i < points.size(); ++i) {
            const cv::Point pos = points[i].pt * scale;
            const auto feature = ids.at(i);
            auto old = last.find(feature);
            if (old != last.end())
                cv::line(view, old->second, pos, {0, 200, 255}, 1);
            cv::circle(view, pos, 2, {0, 255, 0}, -1);
            current.emplace(feature, pos);
        }
        last = std::move(current);
        if (!frame.overlay.empty())
            cv::putText(view, frame.overlay, {5, 18}, cv::FONT_HERSHEY_SIMPLEX, 0.5, {0, 0, 255}, 1);
        views.push_back(view);
        width += view.cols;
        height = std::max(height, view.rows);
    }
    cv::Mat mosaic = cv::Mat::zeros(height, width, CV_8UC3);
    int x = 0;
    for (const auto& eye : views) {
        eye.copyTo(mosaic(cv::Rect(x, 0, eye.cols, eye.rows)));
        x += eye.cols;
    }
    return mosaic;
}
} // namespace

void RosBridge::preview_loop() {
    using Clock = std::chrono::steady_clock;
    std::map<size_t, FeaturePixels> previous;
    int64_t last_stamp = 0;
    while (!ordered_stop) {
        const auto next = Clock::now() + std::chrono::milliseconds(100);
        try {
            const bool jpeg = preview_jpeg->get_subscription_count() > 0;
            const bool raw = preview_raw->get_subscription_count() > 0;
            if (!jpeg && !raw) {
                std::this_thread::sleep_until(next);
                continue;
            }
            std::unique_ptr<TrackPreview> frame;
            {
                std::unique_lock<std::mutex> lock(preview_mutex);
                preview_requested = true;
                preview_ready.wait_until(lock, next, [&] { return ordered_stop || preview_frame; });
                preview_requested = false;
                if (ordered_stop)
                    return;
                frame = std::move(preview_frame);
            }
            if (!frame)
                continue;
            if (frame->stamp_ns - last_stamp > 500000000)
                previous.clear();
            last_stamp = frame->stamp_ns;
            const cv::Mat mosaic = render_preview(*frame, previous);
            std_msgs::msg::Header header;
            header.frame_id = "cam0";
            header.stamp = rclcpp::Time(frame->stamp_ns);
            if (!mosaic.empty() && jpeg) {
                sensor_msgs::msg::CompressedImage msg;
                msg.header = header;
                msg.format = "bgr8; jpeg compressed bgr8";
                if (cv::imencode(".jpg", mosaic, msg.data, {cv::IMWRITE_JPEG_QUALITY, 75}))
                    preview_jpeg->publish(msg);
            }
            if (!mosaic.empty() && raw)
                preview_raw->publish(*cv_bridge::CvImage(header, "bgr8", mosaic).toImageMsg());
        } catch (const std::exception& e) {
            RCLCPP_WARN_THROTTLE(_node->get_logger(), *_node->get_clock(), 5000, "跳过特征预览帧：%s",
                                 e.what());
        }
        std::this_thread::sleep_until(next);
    }
}

void RosBridge::publish_images() {

    // Return if we have already visualized
    if (_app->get_state() == nullptr)
        return;
    if (last_visualization_timestamp_image == _app->get_state()->_timestamp && _app->initialized())
        return;
    last_visualization_timestamp_image = _app->get_state()->_timestamp;

    // Check if we have subscribers
    if (it_pub_tracks.getNumSubscribers() == 0)
        return;

    // Get our image of history tracks
    cv::Mat img_history = _app->render_track_history();
    if (img_history.empty())
        return;

    // Create our message
    std_msgs::msg::Header header;
    header.stamp = _node->now();
    header.frame_id = "cam0";
    sensor_msgs::msg::Image::SharedPtr exl_msg = cv_bridge::CvImage(header, "bgr8", img_history).toImageMsg();

    // Publish
    {
        xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
        it_pub_tracks.publish(exl_msg);
    }
}

void RosBridge::publish_features() {

    // Check if we have subscribers
    if (pub_points_msckf->get_subscription_count() == 0 && pub_points_slam->get_subscription_count() == 0 &&
        pub_points_aruco->get_subscription_count() == 0 && pub_points_sim->get_subscription_count() == 0)
        return;

    // Get our good MSCKF features
    std::vector<Eigen::Vector3d> feats_msckf = _app->get_good_features_MSCKF();
    sensor_msgs::msg::PointCloud2 cloud = RosConversions::get_ros_pointcloud(_node, feats_msckf);
    {
        xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
        pub_points_msckf->publish(cloud);
    }

    // Get our good SLAM features
    std::vector<Eigen::Vector3d> feats_slam = _app->active_landmarks();
    sensor_msgs::msg::PointCloud2 cloud_SLAM = RosConversions::get_ros_pointcloud(_node, feats_slam);
    {
        xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
        pub_points_slam->publish(cloud_SLAM);
    }

    // Get our good ARUCO features
    std::vector<Eigen::Vector3d> feats_aruco = _app->active_fiducials();
    sensor_msgs::msg::PointCloud2 cloud_ARUCO = RosConversions::get_ros_pointcloud(_node, feats_aruco);
    {
        xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
        pub_points_aruco->publish(cloud_ARUCO);
    }

    // Skip the rest of we are not doing simulation
    if (_sim == nullptr)
        return;

    // Get our good SIMULATION features
    std::vector<Eigen::Vector3d> feats_sim = _sim->get_map_vec();
    sensor_msgs::msg::PointCloud2 cloud_SIM = RosConversions::get_ros_pointcloud(_node, feats_sim);
    {
        xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
        pub_points_sim->publish(cloud_SIM);
    }
}

void RosBridge::publish_groundtruth() {

    // Our groundtruth state
    Eigen::Matrix<double, 17, 1> state_gt;

    // We want to publish in the IMU clock frame
    // The timestamp in the state will be the last camera time
    double t_ItoC = _app->get_state()->_calib_dt_CAMtoIMU->value()(0);
    double timestamp_inI = _app->get_state()->_timestamp + t_ItoC;

    // Check that we have the timestamp in our GT file [time(sec),q_GtoI,p_IinG,v_IinG,b_gyro,b_accel]
    if (_sim == nullptr &&
        (gt_states.empty() || !DatasetReader::get_gt_state(timestamp_inI, state_gt, gt_states))) {
        return;
    }

    // Get the simulated groundtruth
    // NOTE: we get the true time in the IMU clock frame
    if (_sim != nullptr) {
        timestamp_inI = _app->get_state()->_timestamp + _sim->get_true_parameters().calib_camimu_dt;
        if (!_sim->get_state(timestamp_inI, state_gt))
            return;
    }

    // Get the GT and system state state
    Eigen::Matrix<double, 16, 1> state_ekf = _app->get_state()->_imu->value();

    // Create pose of IMU
    geometry_msgs::msg::PoseStamped poseIinM;
    poseIinM.header.stamp = RosConversions::get_time_from_seconds(timestamp_inI);
    poseIinM.header.frame_id = "global";
    poseIinM.pose.orientation.x = state_gt(1, 0);
    poseIinM.pose.orientation.y = state_gt(2, 0);
    poseIinM.pose.orientation.z = state_gt(3, 0);
    poseIinM.pose.orientation.w = state_gt(4, 0);
    poseIinM.pose.position.x = state_gt(5, 0);
    poseIinM.pose.position.y = state_gt(6, 0);
    poseIinM.pose.position.z = state_gt(7, 0);
    {
        xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
        pub_posegt->publish(poseIinM);
    }

    // Append to our pose vector
    poses_gt.push_back(poseIinM);

    // Create our path (imu)
    // NOTE: We downsample the number of poses as needed to prevent rviz crashes
    // NOTE: https://github.com/ros-visualization/rviz/issues/1107
    nav_msgs::msg::Path arrIMU;
    arrIMU.header.stamp = _node->now();
    arrIMU.header.frame_id = "global";
    for (size_t i = 0; i < poses_gt.size(); i += std::floor((double)poses_gt.size() / 16384.0) + 1) {
        arrIMU.poses.push_back(poses_gt.at(i));
    }
    {
        xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
        pub_pathgt->publish(arrIMU);
    }

    // Publish our transform on TF
    geometry_msgs::msg::TransformStamped trans;
    trans.header.stamp = _node->now();
    trans.header.frame_id = "global";
    trans.child_frame_id = "truth";
    trans.transform.rotation.x = state_gt(1, 0);
    trans.transform.rotation.y = state_gt(2, 0);
    trans.transform.rotation.z = state_gt(3, 0);
    trans.transform.rotation.w = state_gt(4, 0);
    trans.transform.translation.x = state_gt(5, 0);
    trans.transform.translation.y = state_gt(6, 0);
    trans.transform.translation.z = state_gt(7, 0);
    if (publish_global2imu_tf) {
        {
            xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
            mTfBr->sendTransform(trans);
        }
    }

    //==========================================================================
    //==========================================================================

    // Difference between positions
    double dx = state_ekf(4, 0) - state_gt(5, 0);
    double dy = state_ekf(5, 0) - state_gt(6, 0);
    double dz = state_ekf(6, 0) - state_gt(7, 0);
    double err_pos = std::sqrt(dx * dx + dy * dy + dz * dz);

    // Quaternion error
    Eigen::Matrix<double, 4, 1> quat_gt, quat_st, quat_diff;
    quat_gt << state_gt(1, 0), state_gt(2, 0), state_gt(3, 0), state_gt(4, 0);
    quat_st << state_ekf(0, 0), state_ekf(1, 0), state_ekf(2, 0), state_ekf(3, 0);
    quat_diff = quat_multiply(quat_st, Inv(quat_gt));
    double err_ori = (180 / M_PI) * 2 * quat_diff.block(0, 0, 3, 1).norm();

    //==========================================================================
    //==========================================================================

    // Get covariance of pose
    std::vector<std::shared_ptr<StateBlock>> statevars;
    statevars.push_back(_app->get_state()->_imu->q());
    statevars.push_back(_app->get_state()->_imu->p());
    Eigen::Matrix<double, 6, 6> covariance = FilterMath::marginal_covariance(_app->get_state(), statevars);

    // Calculate NEES values
    // NOTE: need to manually multiply things out to make static asserts work
    // NOTE: https://github.com/rpng/open_vins/pull/226
    // NOTE: https://github.com/rpng/open_vins/issues/236
    // NOTE: https://gitlab.com/libeigen/eigen/-/issues/1664
    Eigen::Vector3d quat_diff_vec = quat_diff.block(0, 0, 3, 1);
    Eigen::Vector3d cov_vec = covariance.block(0, 0, 3, 3).inverse() * 2 * quat_diff.block(0, 0, 3, 1);
    double ori_nees = 2 * quat_diff_vec.dot(cov_vec);
    Eigen::Vector3d errpos = state_ekf.block(4, 0, 3, 1) - state_gt.block(5, 0, 3, 1);
    double pos_nees = errpos.transpose() * covariance.block(3, 3, 3, 3).inverse() * errpos;

    //==========================================================================
    //==========================================================================

    // Update our average variables
    if (!std::isnan(ori_nees) && !std::isnan(pos_nees)) {
        summed_mse_ori += err_ori * err_ori;
        summed_mse_pos += err_pos * err_pos;
        summed_nees_ori += ori_nees;
        summed_nees_pos += pos_nees;
        summed_number++;
    }

    // Nice display for the user
    PRINT_INFO(REDPURPLE
               "error to gt => %.3f, %.3f (deg,m) | rmse => %.3f, %.3f (deg,m) | called %d times\n" RESET,
               err_ori, err_pos, std::sqrt(summed_mse_ori / summed_number),
               std::sqrt(summed_mse_pos / summed_number), (int)summed_number);
    PRINT_INFO(REDPURPLE "nees => %.1f, %.1f (ori,pos) | avg nees = %.1f, %.1f (ori,pos)\n" RESET, ori_nees,
               pos_nees, summed_nees_ori / summed_number, summed_nees_pos / summed_number);

    //==========================================================================
    //==========================================================================
}

void RosBridge::publish_loopclosure_information() {

    // Get the current tracks in this frame
    double active_tracks_time1 = -1;
    double active_tracks_time2 = -1;
    std::unordered_map<size_t, Eigen::Vector3d> active_tracks_posinG;
    std::unordered_map<size_t, Eigen::Vector3d> active_tracks_uvd;
    cv::Mat active_cam0_image;
    _app->get_active_tracks(active_tracks_time1, active_tracks_posinG, active_tracks_uvd);
    _app->get_active_image(active_tracks_time2, active_cam0_image);
    if (active_tracks_time1 == -1)
        return;
    if (_app->get_state()->_clones_IMU.find(active_tracks_time1) == _app->get_state()->_clones_IMU.end())
        return;
    if (active_tracks_time1 != active_tracks_time2)
        return;

    // Default header
    std_msgs::msg::Header header;
    header.stamp = RosConversions::get_time_from_seconds(active_tracks_time1);

    //======================================================
    // Check if we have subscribers for the pose odometry, camera intrinsics, or extrinsics
    if (pub_loop_pose->get_subscription_count() != 0 || pub_loop_extrinsic->get_subscription_count() != 0 ||
        pub_loop_intrinsics->get_subscription_count() != 0) {

        // PUBLISH HISTORICAL POSE ESTIMATE
        nav_msgs::msg::Odometry odometry_pose;
        odometry_pose.header = header;
        odometry_pose.header.frame_id = "global";
        odometry_pose.pose.pose.position.x = _app->get_state()->_clones_IMU.at(active_tracks_time1)->pos()(0);
        odometry_pose.pose.pose.position.y = _app->get_state()->_clones_IMU.at(active_tracks_time1)->pos()(1);
        odometry_pose.pose.pose.position.z = _app->get_state()->_clones_IMU.at(active_tracks_time1)->pos()(2);
        odometry_pose.pose.pose.orientation.x =
            _app->get_state()->_clones_IMU.at(active_tracks_time1)->quat()(0);
        odometry_pose.pose.pose.orientation.y =
            _app->get_state()->_clones_IMU.at(active_tracks_time1)->quat()(1);
        odometry_pose.pose.pose.orientation.z =
            _app->get_state()->_clones_IMU.at(active_tracks_time1)->quat()(2);
        odometry_pose.pose.pose.orientation.w =
            _app->get_state()->_clones_IMU.at(active_tracks_time1)->quat()(3);
        {
            xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
            pub_loop_pose->publish(odometry_pose);
        }

        // PUBLISH IMU TO CAMERA0 EXTRINSIC
        // need to flip the transform to the IMU frame
        Eigen::Vector4d q_ItoC = _app->get_state()->_calib_IMUtoCAM.at(0)->quat();
        Eigen::Vector3d p_CinI = -_app->get_state()->_calib_IMUtoCAM.at(0)->Rot().transpose() *
                                 _app->get_state()->_calib_IMUtoCAM.at(0)->pos();
        nav_msgs::msg::Odometry odometry_calib;
        odometry_calib.header = header;
        odometry_calib.header.frame_id = "imu";
        odometry_calib.pose.pose.position.x = p_CinI(0);
        odometry_calib.pose.pose.position.y = p_CinI(1);
        odometry_calib.pose.pose.position.z = p_CinI(2);
        odometry_calib.pose.pose.orientation.x = q_ItoC(0);
        odometry_calib.pose.pose.orientation.y = q_ItoC(1);
        odometry_calib.pose.pose.orientation.z = q_ItoC(2);
        odometry_calib.pose.pose.orientation.w = q_ItoC(3);
        {
            xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
            pub_loop_extrinsic->publish(odometry_calib);
        }

        // PUBLISH CAMERA0 INTRINSICS
        bool is_fisheye = (std::dynamic_pointer_cast<xingji::sensing::EquidistantCamera>(
                               _app->get_params().camera_intrinsics.at(0)) != nullptr);
        sensor_msgs::msg::CameraInfo cameraparams;
        cameraparams.header = header;
        cameraparams.header.frame_id = "cam0";
        cameraparams.distortion_model = is_fisheye ? "equidistant" : "plumb_bob";
        Eigen::VectorXd cparams = _app->get_state()->_cam_intrinsics.at(0)->value();
        cameraparams.d = {cparams(4), cparams(5), cparams(6), cparams(7)};
        cameraparams.k = {cparams(0), 0, cparams(2), 0, cparams(1), cparams(3), 0, 0, 1};
        {
            xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
            pub_loop_intrinsics->publish(cameraparams);
        }
    }

    //======================================================
    // PUBLISH FEATURE TRACKS IN THE GLOBAL FRAME OF REFERENCE
    if (pub_loop_point->get_subscription_count() != 0) {

        // Construct the message
        sensor_msgs::msg::PointCloud point_cloud;
        point_cloud.header = header;
        point_cloud.header.frame_id = "global";
        for (const auto& feattimes : active_tracks_posinG) {

            // Get this feature information
            size_t featid = feattimes.first;
            Eigen::Vector3d uvd = Eigen::Vector3d::Zero();
            if (active_tracks_uvd.find(featid) != active_tracks_uvd.end()) {
                uvd = active_tracks_uvd.at(featid);
            }
            Eigen::Vector3d pFinG = active_tracks_posinG.at(featid);

            // Push back 3d point
            geometry_msgs::msg::Point32 p;
            p.x = pFinG(0);
            p.y = pFinG(1);
            p.z = pFinG(2);
            point_cloud.points.push_back(p);

            // Push back the uv_norm, uv_raw, and feature id
            // NOTE: we don't use the normalized coordinates to save time here
            // NOTE: they will have to be re-normalized in the loop closure code
            sensor_msgs::msg::ChannelFloat32 p_2d;
            p_2d.values.push_back(0);
            p_2d.values.push_back(0);
            p_2d.values.push_back(uvd(0));
            p_2d.values.push_back(uvd(1));
            p_2d.values.push_back(featid);
            point_cloud.channels.push_back(p_2d);
        }
        {
            xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
            pub_loop_point->publish(point_cloud);
        }
    }

    //======================================================
    // Depth images of sparse points and its colorized version
    if (it_pub_loop_img_depth.getNumSubscribers() != 0 ||
        it_pub_loop_img_depth_color.getNumSubscribers() != 0) {

        // Create the images we will populate with the depths
        std::pair<int, int> wh_pair = {active_cam0_image.cols, active_cam0_image.rows};
        cv::Mat depthmap = cv::Mat::zeros(wh_pair.second, wh_pair.first, CV_16UC1);
        cv::Mat depthmap_viz = active_cam0_image;

        // Loop through all points and append
        for (const auto& feattimes : active_tracks_uvd) {

            // Get this feature information
            size_t featid = feattimes.first;
            Eigen::Vector3d uvd = active_tracks_uvd.at(featid);

            // Skip invalid points
            double dw = 4;
            if (uvd(0) < dw || uvd(0) > wh_pair.first - dw || uvd(1) < dw || uvd(1) > wh_pair.second - dw) {
                continue;
            }

            // Append the depth
            // NOTE: scaled by 1000 to fit the 16U
            // NOTE: access order is y,x (stupid opencv convention stuff)
            depthmap.at<uint16_t>((int)uvd(1), (int)uvd(0)) = (uint16_t)(1000 * uvd(2));

            // Taken from LSD-SLAM codebase segment into 0-4 meter segments:
            // https://github.com/tum-vision/lsd_slam/blob/d1e6f0e1a027889985d2e6b4c0fe7a90b0c75067/lsd_slam_core/src/util/globalFuncs.cpp#L87-L96
            float id = 1.0f / (float)uvd(2);
            float r = (0.0f - id) * 255 / 1.0f;
            if (r < 0)
                r = -r;
            float g = (1.0f - id) * 255 / 1.0f;
            if (g < 0)
                g = -g;
            float b = (2.0f - id) * 255 / 1.0f;
            if (b < 0)
                b = -b;
            uchar rc = r < 0 ? 0 : (r > 255 ? 255 : r);
            uchar gc = g < 0 ? 0 : (g > 255 ? 255 : g);
            uchar bc = b < 0 ? 0 : (b > 255 ? 255 : b);
            cv::Scalar color(255 - rc, 255 - gc, 255 - bc);

            // Small square around the point (note the above bound check needs to take into account this width)
            cv::Point p0(uvd(0) - dw, uvd(1) - dw);
            cv::Point p1(uvd(0) + dw, uvd(1) + dw);
            cv::rectangle(depthmap_viz, p0, p1, color, -1);
        }

        // Create our messages
        header.frame_id = "cam0";
        sensor_msgs::msg::Image::SharedPtr exl_msg1 =
            cv_bridge::CvImage(header, sensor_msgs::image_encodings::TYPE_16UC1, depthmap).toImageMsg();
        {
            xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
            it_pub_loop_img_depth.publish(exl_msg1);
        }
        header.stamp = _node->now();
        header.frame_id = "cam0";
        sensor_msgs::msg::Image::SharedPtr exl_msg2 =
            cv_bridge::CvImage(header, "bgr8", depthmap_viz).toImageMsg();
        {
            xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
            it_pub_loop_img_depth_color.publish(exl_msg2);
        }
    }
}
