// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/replay/audit.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/math/rotation_math.hpp"
#include <opencv2/video/tracking.hpp>
#include <stdexcept>
namespace xingji::replay {
MatchAudit::MatchAudit(const std::shared_ptr<fusion::FilterState>& filter_state) : state(filter_state) {
    if (!state)
        throw std::invalid_argument("Missing filter state for stereo audit");
}

static double distance_px(const Eigen::Matrix3d& E, const cv::Matx33d& K, cv::Point2f x, cv::Point2f y) {
    const Eigen::Vector3d line = E * Eigen::Vector3d(x.x, x.y, 1);
    const double den = std::hypot(line.x() / K(0, 0), line.y() / K(1, 1));
    if (!(den > 1e-12) || !std::isfinite(den))
        return NAN;
    return std::abs(line.dot(Eigen::Vector3d(y.x, y.y, 1))) / den;
}

void MatchAudit::observe(const std::vector<cv::Mat>& left, const std::vector<cv::Mat>& right,
                         const std::vector<cv::Point2f>& p, const std::vector<cv::Point2f>& q,
                         std::vector<uchar>& mask, cv::Size win, int levels, cv::TermCriteria criteria) {
    if (!mode)
        return;
    auto &c0 = *state->_cam_intrinsics_cameras.at(0), &c1 = *state->_cam_intrinsics_cameras.at(1);
    const auto &a = state->_calib_IMUtoCAM.at(0), &b = state->_calib_IMUtoCAM.at(1);
    const Eigen::Matrix3d R = b->Rot() * a->Rot().transpose();
    const Eigen::Vector3d t = b->pos() - R * a->pos();
    const Eigen::Matrix3d E = xingji::sensing::skew_x(t) * R;
    const auto& K = c1.get_K();
    std::vector<size_t> candidates, reverse;
    std::vector<cv::Point2f> seeds, back;
    std::vector<double> epi(p.size(), NAN), fb(p.size(), NAN), reproj(p.size(), NAN);
    auto inside = [](const cv::Point2f& v, const cv::Mat& img) {
        // Match the original integer bounds check, including subpixel border points.
        return std::isfinite(v.x) && std::isfinite(v.y) && int(v.x) >= 0 && int(v.y) >= 0 &&
               int(v.x) < img.cols && int(v.y) < img.rows;
    };
    Eigen::Matrix<double, 3, 4> P;
    P << R, t;
    for (size_t i = 0; i < p.size(); ++i) {
        if (mask[i] != 1 || !inside(p[i], left.front()) || !inside(q[i], right.front()))
            continue;
        candidates.push_back(i);
        const auto x = c0.undistort_cv(p[i]), y = c1.undistort_cv(q[i]);
        epi[i] = distance_px(E, K, x, y);
        if (mode == 'D' || mode == 'E') {
            // Leave LK untouched: the production detector performs D's actual filtering.
            ++checked;
            rejected += !(epi[i] <= 2.0);
        } else if (mode != 'A' && !(epi[i] <= 2.0))
            mask[i] = 0;
        if (mode == 'C' && mask[i]) {
            reverse.push_back(i);
            seeds.push_back(q[i]);
        }
        // Two-view DLT is diagnostic only. Never reject a proposal using its measured outcome.
        if (!std::isfinite(epi[i]))
            continue;
        Eigen::Matrix4d M;
        M.topRows<2>() << -1, 0, x.x, 0, 0, -1, x.y, 0;
        M.row(2) = y.x * P.row(2) - P.row(0);
        M.row(3) = y.y * P.row(2) - P.row(1);
        const Eigen::Vector4d h = M.jacobiSvd(Eigen::ComputeFullV).matrixV().col(3);
        if (std::abs(h.w()) < 1e-12)
            continue;
        const Eigen::Vector3d X = h.hnormalized(), Y = R * X + t;
        if (!(X.z() > 0 && Y.z() > 0))
            continue;
        auto project = [](xingji::sensing::CameraModel& cam, Eigen::Vector3d v) {
            return cam.distort_cv(cv::Point2f(v.x() / v.z(), v.y() / v.z()));
        };
        const auto dl = project(c0, X) - p[i], dr = project(c1, Y) - q[i];
        reproj[i] = std::sqrt((dl.dot(dl) + dr.dot(dr)) / 2.0);
    }
    if (!reverse.empty()) {
        std::vector<uchar> ok;
        cv::calcOpticalFlowPyrLK(right, left, seeds, back, ok, cv::noArray(), win, levels, criteria);
        for (size_t j = 0; j < reverse.size(); ++j) {
            const size_t i = reverse[j];
            if (ok[j] && inside(back[j], left.front()))
                fb[i] = cv::norm(back[j] - p[i]);
            if (!(fb[i] <= 1.0))
                mask[i] = 0;
        }
    }
    for (auto i : candidates)
        matches << frame << ',' << epi[i] << ',' << fb[i] << ','
                << ((mode == 'D' || mode == 'E') ? int(epi[i] <= 2.0) : int(mask[i])) << ',' << reproj[i]
                << '\n';
}
} // namespace xingji::replay
