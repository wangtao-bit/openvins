// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/ros2/ros_bridge.hpp"

namespace xingji::fusion {

void RosBridge::publish_start_offset(const nav_msgs::msg::Odometry& odom) {
    const auto& p = odom.pose.pose.position;
    if (!start_offset.observe({p.x, p.y, p.z}) || !pub_start_offset->get_subscription_count())
        return;

    // Limit the optional display to about 10 Hz, even on a faster camera.
    const auto stamp = rclcpp::Time(odom.header.stamp).nanoseconds();
    if (last_offset_ns >= 0 && stamp >= last_offset_ns && stamp - last_offset_ns < 99000000)
        return;

    using Marker = visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray display;
    display.markers.reserve(6);
    auto add = [&](int id, int type, float red, float green, float blue) -> Marker& {
        auto& m = display.markers.emplace_back();
        m.header = odom.header;
        m.ns = "start_offset";
        m.id = id;
        m.type = type;
        m.action = Marker::ADD;
        m.pose.orientation.w = 1.;
        m.color.r = red;
        m.color.g = green;
        m.color.b = blue;
        m.color.a = 1.f;
        // Don't leave a frozen reading in RViz when live poses stop.
        m.lifetime.sec = 1;
        return m;
    };

    const auto& start = start_offset.start();
    auto& origin = add(0, Marker::SPHERE, .96f, .49f, .06f);
    origin.pose.position.x = start.x();
    origin.pose.position.y = start.y();
    origin.pose.position.z = start.z();
    origin.scale.x = origin.scale.y = origin.scale.z = .065;

    auto& line = add(1, Marker::LINE_LIST, .91f, .49f, .08f);
    line.scale.x = .009;
    line.points = {origin.pose.position, p};

    // Place the three readings above the current axes, in RViz axis colors.
    auto label = [&](int id, double height, float red, float green, float blue, const std::string& text) {
        auto& marker = add(id, Marker::TEXT_VIEW_FACING, red, green, blue);
        marker.pose.position = p;
        marker.pose.position.z += height;
        marker.scale.z = .12;
        marker.text = text;
    };
    label(2, 1.18, .72f, .14f, .12f, start_offset.axis_text(0));
    label(3, .97, .02f, .42f, .22f, start_offset.axis_text(1));
    label(4, .76, .05f, .28f, .72f, start_offset.axis_text(2));
    label(5, .50, .08f, .15f, .25f, start_offset.distance_text());
    pub_start_offset->publish(display);
    last_offset_ns = stamp;
}
} // namespace xingji::fusion
