#include "xingji/bootstrap/initial_bias_guard.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"
#include <limits>
#include <stdexcept>

using namespace xingji::fusion;
using namespace Eigen;

static void check(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}

static const Vector3d prior(0.11, -0.10, 0.07);

static std::shared_ptr<FilterState> make_state(double error = 1.3, double sigma = 0.5, double cross = 0.002) {
    FilterConfig options;
    auto s = std::make_shared<FilterState>(options);
    VectorXd x = s->_imu->value();
    x.tail<3>() = prior + error * Vector3d::UnitX();
    s->_imu->set_value(x);
    MatrixXd P = 0.01 * MatrixXd::Identity(15, 15);
    P.bottomRightCorner<3, 3>() = sigma * sigma * Matrix3d::Identity();
    P(3, 12) = P(12, 3) = cross;
    FilterMath::set_initial_covariance(s, P, {s->_imu});
    return s;
}

static void skipped(const std::shared_ptr<FilterState>& s, bool dynamic = true,
                    const Vector3d& center = prior) {
    const auto P = FilterMath::full_covariance(s);
    const auto x = s->_imu->value();
    InitialBiasGuard guard;
    check(!guard.apply_once(s, dynamic, center) && guard.checked && !guard.applied,
          "unexpected startup correction");
    check(!guard.apply_once(s, true, prior) && s->_imu->value() == x && FilterMath::full_covariance(s) == P,
          "skip must consume the only opportunity without changing the state");
}

static void regularization_tests(double sigma) {
    const Matrix3d inflated = 0.25 * Matrix3d::Identity();
    auto unchanged = [&](bool dynamic, size_t inliers, double step, const Matrix3d& prior_cov, MatrixXd cov) {
        VectorXd dx = Vector3d(step, 0, 0);
        const MatrixXd original = cov;
        StartupBiasRegularization reg;
        reg.dynamic = dynamic;
        reg.inliers = inliers;
        reg.apply_once(0, prior_cov, dx, cov);
        check(!reg.applied && reg.checked == (inliers > 0) && dx == Vector3d(step, 0, 0) && cov == original,
              "unexpected change to first visual update");
    };
    unchanged(false, 1, 1, inflated, inflated); // static or externally seeded
    unchanged(true, 0, 1, inflated, inflated);
    unchanged(true, 3, 1, inflated, inflated);
    unchanged(true, 1, 0.6, inflated, inflated);
    unchanged(true, 1, 0.425, inflated, inflated);
    for (double step : {0.40, 0.425}) {
        StartupBiasRegularization first;
        first.dynamic = true;
        first.inliers = 1;
        first.min_step = 0.40;
        first.sigma = sigma;
        VectorXd delta = Vector3d(step, 0, 0);
        MatrixXd posterior = inflated;
        first.apply_once(0, inflated, delta, posterior);
        check(first.checked && first.applied == (step > 0.40), "E15 startup gate boundary");
        check(first.applied ? delta.norm() < 0.02 : delta.norm() == step,
              "E15 incorrect sparse startup delta");
    }
    Matrix3d certain = inflated;
    certain(0, 0) = 0.01;
    unchanged(true, 1, 1, certain, certain); // only uncertainty along the proposed step counts
    Matrix3d invalid = inflated;
    invalid(0, 1) = invalid(1, 0) = 0.5;
    unchanged(true, 1, 1, inflated, invalid);

    // A position residual coupled to ba. Compare with a single stacked linear
    // update about the nonzero initial bias, including a perfectly correlated clone.
    auto actual = make_state(0, 0.5, 0.025), expected = make_state(0, 0.5, 0.025);
    for (auto& s : {actual, expected}) {
        s->_timestamp = 1;
        FilterMath::augment_clone(s, Vector3d::Zero());
    }
    MatrixXd H = MatrixXd::Zero(4, 6);
    H(0, 0) = 1;
    H.bottomRightCorner<3, 3>().setIdentity();
    Vector4d residual(0.5, 0, 0, 0);
    Matrix4d noise = Matrix4d::Identity() * (sigma * sigma);
    noise(0, 0) = 0.0025;
    FilterMath::correct(expected, {expected->_imu->p(), expected->_imu->ba()}, H, residual, noise);
    StartupBiasRegularization reg;
    reg.dynamic = true;
    reg.sigma = sigma;
    reg.inliers = 2;
    FilterMath::correct(actual, {actual->_imu->p()}, H.topLeftCorner(1, 3), residual.head(1),
                        noise.topLeftCorner(1, 1), &reg);
    check(reg.checked && reg.applied && std::abs(reg.proposed - 1) < 1e-12 &&
              std::abs(reg.used - (actual->_imu->bias_a() - prior).norm()) < 1e-12 && reg.used < 0.05,
          "unexpected proposed or regularized step");
    check(actual->_imu->value().isApprox(expected->_imu->value()) &&
              actual->_clones_IMU.at(1)->value().isApprox(expected->_clones_IMU.at(1)->value()) &&
              FilterMath::full_covariance(actual).isApprox(FilterMath::full_covariance(expected)),
          "regularized joint update disagrees with stacked measurement");
    VectorXd dx = Vector3d::UnitX();
    MatrixXd cov = inflated;
    reg.apply_once(0, inflated, dx, cov);
    check(dx == Vector3d::UnitX() && cov == inflated, "regularization fired twice");
}

int main() {
    regularization_tests(0.10);
    regularization_tests(0.04);
    skipped(make_state(), false);
    skipped(make_state(0.10));
    skipped(make_state(1.3, 0.02, 0));
    skipped(make_state(0.61, 0.72));     // large bias but not large relative to its uncertainty
    skipped(make_state(1.3, 0.5, 0.01)); // valid covariance, excessive position step
    skipped(make_state(1.3, 0.5, 0.06)); // inconsistent cross covariance
    skipped(make_state(), true, Vector3d::Constant(std::numeric_limits<double>::quiet_NaN()));
    auto bad = make_state();
    FilterMath::set_initial_covariance(bad, -Matrix3d::Identity(), {bad->_imu->ba()});
    skipped(bad);

    auto s = make_state();
    s->_timestamp = 1;
    FilterMath::augment_clone(s, Vector3d::Zero());
    const MatrixXd P = FilterMath::full_covariance(s);
    const MatrixXd C = P.middleCols(12, 3);
    const MatrixXd expected = P - C * C.transpose() / 0.29;
    InitialBiasGuard guard;
    check(guard.apply_once(s, true, prior) && guard.applied, "missed anomalous dynamic startup");
    check((s->_imu->bias_a() - prior).isApprox((1.3 * 0.04 / 0.29) * Vector3d::UnitX()) &&
              std::abs(s->_imu->pos().x() + 0.002 * 1.3 / 0.29) < 1e-12 &&
              s->_clones_IMU.at(1)->pos() == s->_imu->pos() &&
              FilterMath::full_covariance(s).isApprox(expected),
          "prior, correlated state, clone and covariance must agree");
    auto second = make_state();
    const auto x = second->_imu->value();
    check(!guard.apply_once(second, true, prior) && x == second->_imu->value(), "guard fired twice");
    InitialBiasGuard other;
    check(other.apply_once(second, true, prior), "guard leaked between estimators");
}
