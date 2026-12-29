#include "xingji/motion/rotation_consistency.hpp"
#include "xingji/tracking/track_history.hpp"
#include <Eigen/Geometry>
#include <cmath>
#include <limits>
#include <stdexcept>

using namespace Eigen;
using Check = xingji::fusion::RotationConsistency;
using Tracks = std::vector<std::shared_ptr<xingji::sensing::TrackHistory>>;

static void check(bool ok, const char* message) {
    if (!ok)
        throw std::runtime_error(message);
}

static void test_geometry() {
    const Matrix3d gyro = AngleAxisd(.2, Vector3d::UnitY()).toRotationMatrix();
    const Matrix3d actual = AngleAxisd(.01, Vector3d::UnitZ()) * gyro;
    const Vector3d baseline(-.08, 0, 0), translation(.04, -.02, .015);
    const Vector2d focal(400, 330), center(320, 240);
    Tracks tracks;
    for (int y = 0; y < 5; ++y) {
        for (int x = 0; x < 6; ++x) {
            const Vector3d p = Vector3d(.19 * x - .61, .21 * (y - 2), 1.) * (1. + .19 * ((x + 5 * y) % 11));
            auto f = std::make_shared<xingji::sensing::TrackHistory>();
            f->featid = tracks.size();
            f->to_delete = false;
            for (int eye : {0, 1}) {
                const Vector2d prev = (p + eye * baseline).hnormalized();
                const Vector2d now = (actual * p + translation + eye * baseline).hnormalized();
                f->timestamps[eye] = {1., 1.033};
                f->uvs_norm[eye] = {prev.cast<float>(), now.cast<float>()};
                f->uvs[eye] = {(center + focal.cwiseProduct(prev)).cast<float>(),
                               (center + focal.cwiseProduct(now)).cast<float>()};
            }
            tracks.push_back(f);
        }
    }
    auto fit = [&](const Matrix3d& predicted, double stamp = 1.033) {
        return Check::estimate(tracks, 0, 1, 1., stamp, predicted, Matrix3d::Identity(), baseline, focal, 640,
                               480);
    };
    auto obs = fit(gyro);
    check(obs.disagrees() && obs.inliers == 30 && std::abs(obs.angle_deg - .573) < .01,
          "rotation with free translation");
    obs = fit(actual);
    check(!obs.disagrees() && obs.inliers == 30 && obs.angle_deg < .001, "translation alone voted");
    check(fit(gyro, 1.1).points == 0, "long interval");
    tracks[0]->uvs_norm[0].back().x() += .2f;
    tracks[1]->to_delete = true;
    tracks[2]->timestamps[1][0] = .97;
    obs = fit(gyro);
    check(obs.points == 28 && obs.inliers == 27 && obs.disagrees(), "outlier and stale tracks");
    for (auto& f : tracks)
        f->uvs[0].back() = Vector2f(40, 50);
    obs = fit(gyro);
    check(obs.cells == 1 && !obs.disagrees(), "clustered support");
    for (auto& f : tracks)
        f->timestamps.erase(1);
    check(fit(gyro).points == 0, "missing right eye");
}

static void test_votes() {
    using Obs = Check::Observation;
    const Obs good{15, 12, 6, .6};
    check(good.disagrees(), "strong observation");
    for (const auto& bad : {Obs{15, 9, 6, .6}, Obs{15, 12, 4, .6}, Obs{20, 12, 6, .6}, Obs{15, 12, 6, .34},
                            Obs{15, 12, 6, 2.1}})
        check(!bad.disagrees(), "weak or implausible observation");
    Check detector;
    for (int i = 0; i < 12; ++i)
        check(!detector.observe(1. + i / 30., i % 5 == 1 ? good : Obs{}), "sparse votes accumulated");
    check(!detector.observe(1. + 12 / 30., {}), "sparse votes accumulated");
    check(!detector.observe(1. + 13 / 30., good), "premature trigger");
    check(detector.observe(1. + 14 / 30., good), "four recent votes");
    for (int i = 15; i < 74; ++i)
        check(detector.observe(1. + i / 30., {}), "hold expired early");
    check(!detector.observe(1. + 14 / 30. + 2.005, {}), "hold did not expire");
    for (double stamp : {4.09, 4.0, 4.19, std::numeric_limits<double>::quiet_NaN()}) {
        detector = {};
        for (int i = 0; i < 4; ++i)
            check(detector.observe(4. + .03 * i, good) == (i == 3), "vote threshold");
        check(!detector.observe(stamp, good) && !detector.observe(4.2, good),
              "invalid timing did not clear hold");
    }
}

int main() {
    test_geometry();
    test_votes();
}
