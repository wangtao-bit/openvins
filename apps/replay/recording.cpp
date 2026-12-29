// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/replay/recording.hpp"
#include <fstream>
#include <sstream>
#include <algorithm>
namespace xingji::replay {
namespace fs = std::filesystem;
std::vector<xingji::sensing::InertialSample> read_imu(const fs::path& path) {
    std::ifstream in(path);
    std::string line;
    if (!std::getline(in, line))
        throw std::runtime_error("Cannot read IMU header: " + path.string());
    const bool metadata = line.find(",gyro_dt_us,accel_dt_us,gyro_cal,accel_cal") != std::string::npos;
    std::vector<xingji::sensing::InertialSample> data;
    while (std::getline(in, line)) {
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream row(line);
        int64_t ns;
        xingji::sensing::InertialSample d;
        if (!(row >> ns >> d.wm.x() >> d.wm.y() >> d.wm.z() >> d.am.x() >> d.am.y() >> d.am.z()))
            throw std::runtime_error("Invalid IMU sample");
        if (metadata && !(row >> d.gyro_dt_us >> d.accel_dt_us >> d.gyro_cal >> d.accel_cal))
            throw std::runtime_error("Invalid PX4 IMU metadata");
        d.timestamp = ns * 1e-9;
        if (!data.empty() && d.timestamp <= data.back().timestamp)
            throw std::runtime_error("Unordered IMU");
        data.push_back(d);
    }
    if (data.empty())
        throw std::runtime_error("Missing IMU");
    return data;
}

std::vector<int64_t> stamps(const fs::path& dir) {
    std::vector<int64_t> ns;
    for (const auto& f : fs::directory_iterator(dir))
        if (f.path().extension() == ".bmp")
            ns.push_back(std::stoll(f.path().stem()));
    std::sort(ns.begin(), ns.end());
    return ns;
}

} // namespace xingji::replay
