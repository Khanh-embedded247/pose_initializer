#ifndef VEHICLE__LOCALIZATION_UTIL__TREE_STRUCTURED_PARZEN_ESTIMATOR_H_
#define VEHICLE__LOCALIZATION_UTIL__TREE_STRUCTURED_PARZEN_ESTIMATOR_H_
#include <cstdint>
#include <random>
#include <vector>

namespace vehicle::localization::utils
{
class TreeStructuredParzenEstimator
{
public:
  using Input = std::vector<double>;
  using Score = double;
  struct Trial
  {
    Input input;
    Score score;
  };

  enum Direction {
    MINIMIZE = 0,
    MAXIMIZE = 1,
  };

  enum Index {
    TRANS_X = 0,
    TRANS_Y = 1,
    TRANS_Z = 2,
    ANGLE_X = 3,
    ANGLE_Y = 4,
    ANGLE_Z = 5,
    INDEX_NUM = 6,
  };

  TreeStructuredParzenEstimator() = delete;
  TreeStructuredParzenEstimator(
    const Direction direction, const int64_t n_startup_trials, std::vector<double> sample_mean,
    std::vector<double> sample_stddev);
  void add_trial(const Trial & trial);
  [[nodiscard]] Input get_next_input() const;

private:
  static constexpr double max_good_rate = 0.10;
  static constexpr int64_t n_ei_candidates = 100;

  static std::mt19937_64 engine;

  [[nodiscard]] double compute_log_likelihood_ratio(const Input & input) const;
  [[nodiscard]] static double log_gaussian_pdf(
    const Input & input, const Input & mu, const Input & sigma);

  std::vector<Trial> trials_;
  int64_t above_num_;
  const Direction direction_;
  const int64_t n_startup_trials_;
  const int64_t input_dimension_;
  const std::vector<double> sample_mean_;
  const std::vector<double> sample_stddev_;
  Input base_stddev_;
};
}  // namespace vehicle::localization::utils

#endif  // VEHICLE__LOCALIZATION_UTIL__TREE_STRUCTURED_PARZEN_ESTIMATOR_H_
