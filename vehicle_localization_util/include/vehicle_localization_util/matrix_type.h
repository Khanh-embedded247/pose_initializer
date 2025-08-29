#ifndef VEHICLE__LOCALIZATION_UTIL__MATRIX_TYPE_HPP_
#define VEHICLE__LOCALIZATION_UTIL__MATRIX_TYPE_HPP_

#include <Eigen/Core>

namespace vehicle::localization::utils
{
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using RowMatrixXd = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
}  // namespace vehicle::localization_util

#endif  // VEHICLE__LOCALIZATION_UTIL__MATRIX_TYPE_HPP_
