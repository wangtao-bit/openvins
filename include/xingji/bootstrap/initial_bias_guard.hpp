#pragma once

#include <Eigen/Core>
#include <memory>

namespace xingji::fusion {
class FilterState;

/// Experimental, per-estimator regularization after the first completed visual update.
struct InitialBiasGuard {
    bool checked = false, dynamic = false, applied = false;
    double before = 0, sigma_dir = 0, after = 0; // m/s^2, relative to the configured bias
    double dp = 0, dv = 0, dtheta = 0;           // proposed error-state update in m, m/s, rad

    bool apply_once(const std::shared_ptr<FilterState>& state, bool dynamic_init,
                    const Eigen::Vector3d& prior);
};

/// First nonempty MSCKF update only. All bias diagnostics are in m/s^2.
struct StartupBiasRegularization {
    bool checked = false, dynamic = false, applied = false;
    size_t inliers = 0;
    double sigma = 0.10;    // standard deviation of the zero-increment prior, m/s^2
    double min_step = 0.60; // m/s^2, preserve the original gate unless explicitly configured
    double sigma_dir = 0, proposed = 0, used = 0;

    void apply_once(int ba_id, const Eigen::Matrix3d& prior_cov, Eigen::VectorXd& dx,
                    Eigen::MatrixXd& posterior);
};
} // namespace xingji::fusion
