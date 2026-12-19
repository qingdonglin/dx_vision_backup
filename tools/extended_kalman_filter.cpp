#include "extended_kalman_filter.hpp"

#include <cmath>
#include <numeric>
#include <utility>

namespace tools
{
ExtendedKalmanFilter::ExtendedKalmanFilter(
  const Eigen::VectorXd & x0, const Eigen::MatrixXd & P0,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> x_add)
: x(x0), P(P0), I(Eigen::MatrixXd::Identity(x0.rows(), x0.rows())), x_add(x_add)
{
  data["residual_yaw"] = 0.0;
  data["residual_pitch"] = 0.0;
  data["residual_distance"] = 0.0;
  data["residual_angle"] = 0.0;
  data["nis"] = 0.0;
  // NEES needs ground truth. Keep legacy plot keys with an explicit validity flag.
  data["nees_valid"] = 0.0;
  data["nees"] = 0.0;
  data["nis_fail"] = 0.0;
  data["nees_fail"] = 0.0;
  data["recent_nis_failures"] = 0.0;
}

Eigen::VectorXd ExtendedKalmanFilter::predict(const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q)
{
  return predict(F, Q, [&](const Eigen::VectorXd & x) { return F * x; });
}

Eigen::VectorXd ExtendedKalmanFilter::predict(
  const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> f)
{
  P = F * P * F.transpose() + Q;
  x = f(x);
  return x;
}

Eigen::VectorXd ExtendedKalmanFilter::update(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract)
{
  return update(z, H, R, [&](const Eigen::VectorXd & x) { return H * x; }, z_subtract);
}

Eigen::VectorXd ExtendedKalmanFilter::update(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> h,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract)
{
  // Innovation and S must both use the prior. Do not partially publish a failed update.
  last_update_ok = false;
  data["update_ok"] = 0;
  if (
    z.size() == 0 || !z.allFinite() || !H.allFinite() || !R.allFinite() || !x.allFinite() ||
    !P.allFinite())
    return x;
  const Eigen::VectorXd innovation = z_subtract(z, h(x));
  const Eigen::MatrixXd PHt = P * H.transpose();
  const Eigen::MatrixXd S = H * PHt + R;
  if (!innovation.allFinite() || !S.allFinite()) return x;
  const Eigen::LLT<Eigen::MatrixXd> factor(S);
  if (factor.info() != Eigen::Success) return x;
  const double nis = innovation.dot(factor.solve(innovation));
  if (!std::isfinite(nis) || nis < 0) return x;

  const Eigen::MatrixXd K = factor.solve(PHt.transpose()).transpose();
  const Eigen::MatrixXd A = I - K * H;
  Eigen::MatrixXd posterior = A * P * A.transpose() + K * R * K.transpose();
  Eigen::VectorXd corrected = x_add(x, K * innovation);
  if (!posterior.allFinite() || !corrected.allFinite()) return x;
  P = (0.5 * posterior + 0.5 * posterior.transpose()).eval();
  x = std::move(corrected);
  last_update_ok = true;
  data["update_ok"] = 1;
  last_nis = nis;
  data["nis"] = nis;

  // Upper 95% chi-square quantile for the 1..4 dimensional measurements used here.
  constexpr double thresholds[] = {0, 3.841459, 5.991465, 7.814728, 9.487729};
  const bool supported = innovation.size() <= 4;
  const bool failed = supported && nis > thresholds[innovation.size()];
  data["nis_fail"] = failed;
  data["nis_test_valid"] = supported;
  if (supported) {
    recent_nis_failures.push_back(failed);
    while (recent_nis_failures.size() > window_size) recent_nis_failures.pop_front();
  }
  const int failures = std::accumulate(recent_nis_failures.begin(), recent_nis_failures.end(), 0);
  data["recent_nis_failures"] =
    recent_nis_failures.empty() ? 0.0 : static_cast<double>(failures) / recent_nis_failures.size();
  const char * keys[] = {"residual_yaw", "residual_pitch", "residual_distance", "residual_angle"};
  for (int i = 0; i < 4; ++i) data[keys[i]] = i < innovation.size() ? innovation[i] : 0.0;
  return x;
}

}  // namespace tools
