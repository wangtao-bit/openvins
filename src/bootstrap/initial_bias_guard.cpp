#include "xingji/bootstrap/initial_bias_guard.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"
#include <Eigen/Cholesky>
#include <cmath>

namespace xingji::fusion {

void StartupBiasRegularization::apply_once(int id, const Eigen::Matrix3d& prior_cov, Eigen::VectorXd& dx,
                                           Eigen::MatrixXd& P) {
    if (checked || !inliers)
        return;
    checked = true;
    const Eigen::Vector3d step = dx.segment<3>(id);
    proposed = used = step.norm();
    if (!dynamic || inliers > 2 || !dx.allFinite() || !std::isfinite(proposed) || proposed == 0 ||
        !prior_cov.allFinite())
        return;

    // Only reclaim inflated startup uncertainty in a poorly constrained update.
    // This is a prior on the increment, not a sensor reading.
    if (!(sigma > 0) || !std::isfinite(sigma))
        return;
    const Eigen::Vector3d direction = step / proposed;
    sigma_dir = std::sqrt(direction.dot(prior_cov * direction));
    if (!(sigma_dir > 0.4 && min_step > 0 && proposed > min_step) || !std::isfinite(sigma_dir))
        return;
    if (!P.allFinite() || !P.isApprox(P.transpose()) || P.diagonal().minCoeff() < 0)
        return;

    // Condition the visual posterior on a zero *increment* about the pre-update
    // estimate. Inject once, including the correlated pose, velocity and clones.
    const Eigen::Matrix3d S = P.block<3, 3>(id, id) + sigma * sigma * Eigen::Matrix3d::Identity();
    const Eigen::LLT<Eigen::Matrix3d> llt(S);
    if (llt.info() != Eigen::Success)
        return;
    const Eigen::MatrixXd cross = P.middleCols(id, 3);
    const Eigen::MatrixXd gain = llt.solve(cross.transpose()).transpose();
    Eigen::VectorXd corrected = dx;
    corrected.noalias() -= gain * step;
    Eigen::MatrixXd cov = P;
    cov.triangularView<Eigen::Upper>() -= gain * cross.transpose();
    cov = cov.selfadjointView<Eigen::Upper>();
    if (!corrected.allFinite() || !cov.allFinite() || cov.diagonal().minCoeff() < 0)
        return;
    // Exact clones can make the joint covariance singular. Validate on a copy.
    Eigen::MatrixXd check = cov;
    check.diagonal().array() += 1e-12;
    if (check.llt().info() != Eigen::Success)
        return;
    used = corrected.segment<3>(id).norm();
    dx.swap(corrected);
    P.swap(cov);
    applied = true;
}

bool InitialBiasGuard::apply_once(const std::shared_ptr<FilterState>& state, bool dynamic_init,
                                  const Eigen::Vector3d& prior) {
    if (checked)
        return false;
    checked = true;
    dynamic = dynamic_init;
    const auto& imu = state->_imu;
    const Eigen::Vector3d residual = prior - imu->bias_a();
    before = after = residual.norm();
    if (!dynamic || !imu->value().allFinite() || !std::isfinite(before) || before == 0)
        return false;

    // The configured bias was already used by the initializer. This is a weak
    // regularizer for large startup excursions, NOT an independent measurement.
    constexpr double sigma = 0.20;
    const Eigen::Matrix3d Pba = FilterMath::marginal_covariance(state, {imu->ba()});
    if (!Pba.allFinite() || !Pba.isApprox(Pba.transpose()) || Pba.llt().info() != Eigen::Success)
        return false;
    const Eigen::Vector3d u = residual / before;
    sigma_dir = std::sqrt(u.dot(Pba * u));
    if (!(sigma_dir > sigma && before > 3 * sigma && before > 2 * std::hypot(sigma_dir, sigma)))
        return false;

    // Clones can make P singular. Tolerate roundoff in the validation copy only.
    Eigen::MatrixXd P = FilterMath::full_covariance(state);
    if (!P.allFinite() || !P.isApprox(P.transpose()) || P.diagonal().minCoeff() < 0)
        return false;
    const Eigen::Matrix3d noise = sigma * sigma * Eigen::Matrix3d::Identity();
    const Eigen::VectorXd dx = P.middleCols(imu->ba()->id(), 3) * (Pba + noise).llt().solve(residual);
    P.diagonal().array() += 1e-12;
    if (!dx.allFinite() || P.llt().info() != Eigen::Success)
        return false;
    dp = dx.segment<3>(imu->p()->id()).norm();
    dv = dx.segment<3>(imu->v()->id()).norm();
    dtheta = dx.segment<3>(imu->q()->id()).norm();
    if (dp > 0.02 || dv > 0.20 || dtheta > 0.10 || dx.segment<3>(imu->bg()->id()).norm() > 0.02)
        return false;

    // Update correlated velocity, attitude, clones and covariance together.
    FilterMath::correct(state, {imu->ba()}, Eigen::Matrix3d::Identity(), residual, noise);
    after = (prior - imu->bias_a()).norm();
    applied = true;
    return true;
}
} // namespace xingji::fusion
