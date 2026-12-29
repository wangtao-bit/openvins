// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "xingji/model/samples.hpp"
#include <filesystem>
#include <cstdint>
namespace xingji::replay {
std::vector<sensing::InertialSample> read_imu(const std::filesystem::path& file);
std::vector<int64_t> stamps(const std::filesystem::path& folder);
} // namespace xingji::replay
