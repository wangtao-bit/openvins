// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "xingji/tracking/keypoint_rays.hpp"
#include <algorithm>
#include <cmath>
#include <vector>
#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#endif

namespace xingji::sensing {
namespace detail {
// Above 0.13 rad, rotation alone can move a pixel at the patch rim by about one pixel.
inline bool rapid_patch_rotation(const Eigen::Matrix3d& rotation) {
    return rotation.allFinite() && rotation.trace() < 1. + 2. * std::cos(.13);
}
// Inverse compositional LK with a gyro-predicted local affine template. q is the predicted center.
template <bool use_neon = true>
inline bool track_rotation_patch(CameraModel& cam, const Eigen::Matrix3d& R, const std::vector<cv::Mat>& left,
                                 const std::vector<cv::Mat>& right, cv::Point2f p, cv::Point2f& q,
                                 int max_level) {
    constexpr int r = 7, n = 2 * r + 1, N = n * n;
    constexpr float limit = 40.f;
    if (left.empty() || right.empty() || max_level < 0)
        return false;
    // Accept both intensity-only pyramids and OpenCV's interleaved gradients.
    const auto stride = [](const auto& p) { return p.size() > 1 && p[1].type() == CV_16SC2 ? 2 : 1; };
    const int ls = stride(left), rs = stride(right);
    const int levels = std::min({max_level, int(left.size() - 1) / ls, int(right.size() - 1) / rs});
    // Check the actual coordinates too. Adding r to a float just below a
    // power of two can round the last bilinear sample onto the image border.
    auto inside = [=](cv::Point2f t, const cv::Mat& m) {
        return t.x >= r && t.y >= r && t.x + r < m.cols - 1 && t.y + r < m.rows - 1;
    };
    // Batch the center and finite differences. Keep the camera's actual lens model.
    const cv::Point2f h(2, 0), v_step(0, 2);
    std::vector<cv::Point2f> rays{p, p + h, p - h, p + v_step, p - v_step};
    normalize_points(cam, rays);
    auto project = [&](cv::Point2f uv) {
        const Eigen::Vector3d a = R * Eigen::Vector3d(uv.x, uv.y, 1.);
        if (!(a.z() > .1))
            return cv::Point2f(NAN, NAN);
        return cam.distort_cv({float(a.x() / a.z()), float(a.y() / a.z())});
    };
    const auto seed = project(rays[0]);
    if (!(seed.x >= 0 && seed.y >= 0 && seed.x < right[0].cols && seed.y < right[0].rows))
        return false;
    const auto x = (project(rays[1]) - project(rays[2])) * .25f;
    const auto y = (project(rays[3]) - project(rays[4])) * .25f;
    float det = x.x * y.y - x.y * y.x;
    if (!(det > .15f && det < 6.f))
        return false;
    // Invert the local rotation warp once. Only the residual translation is optimized.
    auto u = cv::Point2f(y.y, -x.y) / det, v = cv::Point2f(-y.x, x.x) / det;

    float dx[N], dy[N], val[N];
    auto sample = [](const cv::Mat& m, float x, float y) {
        int ix = int(x), iy = int(y);
        float fx = x - ix, fy = y - iy;
        const auto *a = m.ptr<uchar>(iy) + ix, *b = a + m.step;
        return (a[0] + fx * (a[1] - a[0])) * (1.f - fy) + (b[0] + fx * (b[1] - b[0])) * fy;
    };
    for (int l = levels; l >= 0; --l) {
        const auto &a = left.at(l * ls), &b = right.at(l * rs);
        if (a.type() != CV_8UC1 || b.type() != CV_8UC1)
            return false;
        const float s = 1.f / (1 << l);
        auto z = p * s, t = q * s;
        float ex = (r + 1) * (std::abs(u.x) + std::abs(v.x)), ey = (r + 1) * (std::abs(u.y) + std::abs(v.y));
        if (!(z.x > ex && z.y > ey && z.x < a.cols - 1 - ex && z.y < a.rows - 1 - ey)) {
            if (!l)
                return false;
            continue;
        }
        float xx = 0, yy = 0, xy = 0, gx = 0, gy = 0, den = 0;
        float ref[n + 2][n + 2];
        for (int j = 0; j < n + 2; ++j)
            for (int i = 0; i < n + 2; ++i) {
                auto w = z + u * float(i - r - 1) + v * float(j - r - 1);
                if (!(w.x >= 0 && w.y >= 0 && w.x < a.cols - 1 && w.y < a.rows - 1))
                    return false;
                ref[j][i] = sample(a, w.x, w.y);
            }
        for (int j = 1, k = 0; j <= n; ++j)
            for (int i = 1; i <= n; ++i, ++k) {
                float xg = (ref[j][i + 1] - ref[j][i - 1]) * .5f, yg = (ref[j + 1][i] - ref[j - 1][i]) * .5f;
                dx[k] = xg;
                dy[k] = yg;
                val[k] = ref[j][i];
                gx += xg;
                gy += yg;
                xx += xg * xg;
                xy += xg * yg;
                yy += yg * yg;
            }
        // Eliminate an additive brightness offset from the normal equations.
        xx -= gx * gx / N;
        yy -= gy * gy / N;
        xy -= gx * gy / N;
        den = xx * yy - xy * xy;
        if (!(den > 1e-3f && den > 1.f * N * (xx + yy))) {
            if (!l)
                return false;
            continue;
        }
        bool valid = false;
        float err = 0;
        cv::Point2f last;
        for (int it = 0; it < 12; ++it) {
            if (!inside(t, b)) {
                valid = false;
                break;
            }
            float bx = 0, by = 0, sum = 0;
            // Reuse the target row pointers and horizontal interpolation weights. Compute
            // each fraction at its actual coordinate to preserve rounding at powers of two.
            int ix[n];
            float fx[n];
            for (int i = 0; i < n; ++i) {
                const float x = t.x + (i - r);
                ix[i] = int(x);
                fx[i] = x - ix[i];
            }
#if defined(__aarch64__) && defined(__ARM_NEON)
            // A row has 15 samples and needs exactly 16 source bytes. Rounding near
            // powers of two can change an integer index. Fall back in that case.
            static_assert(n == 15, "NEON patch width");
            bool contiguous = ix[0] >= 0 && ix[0] <= b.cols - 16;
            for (int i = 1; i < n; ++i)
                contiguous &= ix[i] == ix[0] + i;
            if (use_neon && contiguous) {
                const float32x4_t weights[] = {vld1q_f32(fx), vld1q_f32(fx + 4), vld1q_f32(fx + 8),
                                               vld1q_f32(fx + 11)};
                auto horizontal = [&](int row, float32x4_t* result) {
                    const uint8x16_t src = vld1q_u8(b.ptr<uchar>(row) + ix[0]);
                    const uint16x8_t lo = vmovl_u8(vget_low_u8(src)), hi = vmovl_high_u8(src);
                    const auto a0 = vcvtq_f32_u32(vmovl_u16(vget_low_u16(lo)));
                    const auto a1 = vcvtq_f32_u32(vmovl_high_u16(lo));
                    const auto a2 = vcvtq_f32_u32(vmovl_u16(vget_low_u16(hi)));
                    const auto a3 = vcvtq_f32_u32(vmovl_high_u16(hi));
                    const auto last = vextq_f32(a2, a3, 3);
                    result[0] = vfmaq_f32(a0, weights[0], vsubq_f32(vextq_f32(a0, a1, 1), a0));
                    result[1] = vfmaq_f32(a1, weights[1], vsubq_f32(vextq_f32(a1, a2, 1), a1));
                    result[2] = vfmaq_f32(a2, weights[2], vsubq_f32(vextq_f32(a2, a3, 1), a2));
                    result[3] = vfmaq_f32(last, weights[3], vsubq_f32(a3, last));
                };
                float32x4_t top[4], bottom[4];
                int cached = -1;
                for (int j = -r, k = 0; j <= r; ++j) {
                    const float y = t.y + j, fy = y - int(y);
                    if (cached != int(y))
                        horizontal(int(y), top);
                    cached = int(y) + 1;
                    horizontal(cached, bottom);
                    float residual[n];
                    // The final four lanes overlap by one pixel to avoid padding or overreads.
                    for (int c = 0; c < 4; ++c) {
                        const int offset = std::min(c * 4, n - 4);
                        auto target = vfmaq_n_f32(vmulq_n_f32(bottom[c], fy), top[c], 1.f - fy);
                        vst1q_f32(residual + offset, vsubq_f32(vld1q_f32(val + k + offset), target));
                        top[c] = bottom[c];
                    }
                    for (int i = 0; i < n; ++i, ++k) {
                        sum += residual[i];
                        bx += residual[i] * dx[k];
                        by += residual[i] * dy[k];
                    }
                }
            } else
#endif
            {
                for (int j = -r, k = 0; j <= r; ++j) {
                    const float y = t.y + j, fy = y - int(y);
                    const auto *top = b.ptr<uchar>(int(y)), *bottom = top + b.step;
                    for (int i = 0; i < n; ++i, ++k) {
                        const int x = ix[i];
                        const float a0 = top[x] + fx[i] * (top[x + 1] - top[x]);
                        const float a1 = bottom[x] + fx[i] * (bottom[x + 1] - bottom[x]);
                        const float e = val[k] - (a0 * (1.f - fy) + a1 * fy);
                        sum += e;
                        bx += e * dx[k];
                        by += e * dy[k];
                    }
                }
            }
            valid = true;
            bx -= gx * sum / N;
            by -= gy * sum / N;
            cv::Point2f d((yy * bx - xy * by) / den, (xx * by - xy * bx) / den);
            t += d;
            if (d.dot(d) < .0009f)
                break;
            if (it && (d + last).dot(d + last) < .0025f) {
                t -= .5f * d;
                break;
            }
            last = d;
        }
        if (valid && !inside(t, b))
            valid = false;
        if (valid && l == 0) {
            err = 0;
            for (int j = -r, k = 0; j <= r; ++j)
                for (int i = -r; i <= r; ++i, ++k)
                    err += std::abs(val[k] - sample(b, t.x + i, t.y + j));
        }
        if (valid)
            q = t / s;
        if (!l)
            return valid && err < N * limit;
    }
    return false;
}

} // namespace detail
} // namespace xingji::sensing
