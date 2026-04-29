#pragma once

#include <ceres/ceres.h>

struct UwbbiasPriorFunctor
{
    UwbbiasPriorFunctor(double prior, double sigma)
        : prior_(prior), sigma_(sigma) {}

    template <typename T>
    bool operator()(const T* const bias, T* residual) const
    {
        residual[0] = (bias[0] - T(prior_)) / T(sigma_);
        return true;
    }

    static ceres::CostFunction* Create(const double prior, const double sigma)
    {
        return (new ceres::AutoDiffCostFunction<UwbbiasPriorFunctor, 1, 1>(
            new UwbbiasPriorFunctor(prior, sigma)));
    }

    double prior_;
    double sigma_;
};
