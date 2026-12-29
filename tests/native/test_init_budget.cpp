#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"
#include <stdexcept>

using namespace xingji::fusion;

static void check(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}

static std::shared_ptr<FilterState> make_state() {
    FilterConfig opts;
    auto state = std::make_shared<FilterState>(opts);
    FilterMath::set_initial_covariance(state, 0.01 * Eigen::Matrix3d::Identity(), {state->_imu->p()});
    return state;
}

static bool insert(const std::shared_ptr<FilterState>& s, FilterMath::InitBudget* budget, double residual) {
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(2, 3), L(2, 1), R = 0.01 * Eigen::Matrix2d::Identity();
    H(1, 0) = 1;
    L << 1, 0;
    Eigen::VectorXd r(2);
    r << 0, residual;
    return FilterMath::initialize(s, std::make_shared<xingji::model::VectorBlock>(1), {s->_imu->p()}, H, L, R,
                                  r, 1, budget);
}

int main() {
    auto a = make_state(), b = make_state();
    FilterMath::InitBudget ample{0.1};
    check(insert(a, nullptr, 0.1) && insert(b, &ample, 0.1) && !ample.limited &&
              (a->_imu->pos() - b->_imu->pos()).norm() < 1e-12 &&
              FilterMath::full_covariance(a) == FilterMath::full_covariance(b),
          "small updates must not change");
    auto c = make_state();
    FilterMath::InitBudget budget{0.025};
    check(insert(c, &budget, 0.1) && std::abs(c->_imu->pos().x() - 0.02) < 1e-12 &&
              std::abs(FilterMath::marginal_covariance(c, {c->_imu->p()})(0, 0) - 0.008) < 1e-12,
          "state and covariance must use the same adjusted noise");
    check(insert(c, &budget, 0.1) && budget.limited == 2 && std::abs(budget.peak_m - 0.05) < 1e-12 &&
              std::abs(c->_imu->pos().norm() + budget.remaining_m - 0.025) < 1e-12 && budget.remaining_m >= 0,
          "landmarks exceeded their shared frame budget");
    const auto P = FilterMath::full_covariance(c);
    const auto x = c->_imu->value();
    FilterMath::InitBudget tiny{1e-10};
    check(!insert(c, &tiny, 10) && !tiny.rejected && !tiny.peak_m, "original innovation gate bypassed");
    check(!insert(c, &tiny, 0.1) && tiny.rejected == 1 && P == FilterMath::full_covariance(c) &&
              x == c->_imu->value(),
          "failed insertion modified state");
}
