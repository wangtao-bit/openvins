#include "xingji/camera/pinhole_camera.hpp"
#include "xingji/tracking/rotation_patch.hpp"
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <stdexcept>

static void check(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}
int main() {
    cv::setNumThreads(1);
    xingji::sensing::PinholeCamera camera(320, 240);
    camera.set_value((Eigen::Matrix<double, 8, 1>() << 200, 200, 160, 120, 0, 0, 0, 0).finished());
    cv::Mat src(240, 320, CV_8UC1), dst;
    cv::RNG(39).fill(src, cv::RNG::UNIFORM, 0, 225);
    const double angle = .29;
    const auto R = Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    check(xingji::sensing::detail::rapid_patch_rotation(R) &&
              !xingji::sensing::detail::rapid_patch_rotation(Eigen::Matrix3d::Identity()),
          "unexpected rotation switch");
    cv::Mat transform = cv::getRotationMatrix2D({160, 120}, -angle * 180. / CV_PI, 1.0);
    transform.at<double>(0, 2) += 1.1;
    transform.at<double>(1, 2) -= 0.7;
    cv::warpAffine(src, dst, transform, src.size());
    dst += 15;
    std::vector<cv::Mat> a, b;
    cv::buildOpticalFlowPyramid(src, a, {15, 15}, 3);
    cv::buildOpticalFlowPyramid(dst, b, {15, 15}, 3);
    const cv::Point2f p(160, 120), truth(161.1, 119.3);
    auto q = p;
    using xingji::sensing::detail::track_rotation_patch;
    check(track_rotation_patch(camera, R, a, b, p, q, 3) && cv::norm(q - truth) < .35,
          "rotation/translation/brightness");
    a.resize(1);
    q = truth;
    check(track_rotation_patch(camera, R, a, b, p, q, 3) && cv::norm(q - truth) < .35, "short pyramid");
    check(!track_rotation_patch(camera, R, a, b, {2, 2}, q, 3), "border patch");
    const auto backwards = Eigen::AngleAxisd(CV_PI, Eigen::Vector3d::UnitY()).toRotationMatrix();
    check(!track_rotation_patch(camera, backwards, a, b, p, q, 3), "ray behind camera");
    // On the X5 also compare the vector implementation against scalar LK.
    // Use non-contiguous rows, unaligned starts, and samples near powers of two.
    cv::Mat padded(242, 335, CV_8UC1);
    b[0] = padded(cv::Rect(3, 1, dst.cols, dst.rows));
    dst.copyTo(b[0]);
    cv::RNG rng(147);
    int passed = 0;
    for (int i = 0; i < 2048; ++i) {
        auto x = rng.uniform(7.f, 311.99f), y = rng.uniform(7.f, 231.99f);
        if (i % 5 == 0)
            x = std::nextafter(float(1 << (4 + i % 4)), 0.f);
        if (i % 7 == 0)
            y = std::nextafter(128.f, 0.f);
        if (i % 11 == 0)
            x = std::nextafter(312.f, 0.f);
        if (i % 13 == 0)
            y = 7.f;
        const cv::Point2f base(x, y);
        auto p0 = cv::Point2f((x - truth.x) * std::cos(angle) + (y - truth.y) * std::sin(angle) + p.x,
                              (y - truth.y) * std::cos(angle) - (x - truth.x) * std::sin(angle) + p.y);
        auto fast = base, scalar = base;
        bool ok = track_rotation_patch(camera, R, a, b, p0, fast, 0);
        bool ref = track_rotation_patch<false>(camera, R, a, b, p0, scalar, 0);
        check(ok == ref && fast == scalar, "vector/scalar subpixel mismatch");
        passed += ok;
    }
    check(passed > 500, "insufficient successful subpixel comparisons");
    a[0] = cv::Mat::zeros(src.size(), CV_8UC1);
    check(!track_rotation_patch(camera, R, a, b, p, q, 3), "textureless patch");
}
