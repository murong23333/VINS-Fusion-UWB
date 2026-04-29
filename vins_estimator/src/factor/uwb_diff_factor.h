/*******************************************************
 * UWBDifferentialFactor — Chain Topology Differential Factor
 *
 * Ceres AutoDiff functor implementing paper Eq.(6):
 *   r = (d1 - d2) - (||P_ant - A1|| - ||P_ant - A2||)
 *
 * By differencing sequential multi-anchor ranges, correlated
 * NLOS bias cancels out intrinsically, preserving structural
 * constraints without outlier threshold tuning.
 *
 * Optimized variables (parameter blocks):
 *   [0] Body pose in Local frame: [px,py,pz, qx,qy,qz, qw]  (7-dim)
 *   [1] UWB 4-DOF alignment W_T_L:[tx,ty,tz,yaw]             (4-dim)
 *
 * Constants (stored as members):
 *   d1, d2         — two sequential UWB range measurements
 *   A1_w, A2_w     — anchor positions in World frame
 *   x_offset       — UWB antenna offset in Body frame
 *   sigma_diff     — differential noise std
 *
 * Author: Jiaqi Cheng
 *******************************************************/

#pragma once

#include <ceres/ceres.h>
#include <Eigen/Dense>

struct UWBDifferentialFunctor
{
    // Measured ranges to two anchors
    double d1, d2;

    // Anchor world-frame positions
    Eigen::Vector3d A1_w, A2_w;

    // UWB antenna body-frame offset
    Eigen::Vector3d x_offset;

    // Information weight
    double sqrt_info;

    UWBDifferentialFunctor(double _d1, double _d2,
                           const Eigen::Vector3d &_A1_w,
                           const Eigen::Vector3d &_A2_w,
                           const Eigen::Vector3d &_x_offset,
                           double _sigma_diff)
        : d1(_d1), d2(_d2),
          A1_w(_A1_w), A2_w(_A2_w),
          x_offset(_x_offset),
          sqrt_info(1.0 / _sigma_diff)
    {
    }

    template <typename T>
    bool operator()(const T *const pose_body,    // [0]: px,py,pz, qx,qy,qz, qw
                    const T *const uwb_ext,       // [1]: tx,ty,tz,yaw
                    T *residual) const
    {
        // --- 1. Body pose in Local frame (VIO output) ---
        Eigen::Map<const Eigen::Matrix<T, 3, 1>> P_L(pose_body);
        Eigen::Map<const Eigen::Quaternion<T>>   Q_L(pose_body + 3);

        // --- 2. W_T_L alignment: [tx, ty, tz, yaw] ---
        Eigen::Map<const Eigen::Matrix<T, 3, 1>> W_t_L(uwb_ext);
        T yaw = uwb_ext[3];

        // Rz(yaw) as quaternion
        Eigen::Quaternion<T> W_R_L;
        W_R_L.w() = ceres::cos(yaw / T(2.0));
        W_R_L.x() = T(0.0);
        W_R_L.y() = T(0.0);
        W_R_L.z() = ceres::sin(yaw / T(2.0));

        // --- 3. Local → World transformation ---
        Eigen::Matrix<T, 3, 1> P_B_world = W_R_L * P_L + W_t_L;
        Eigen::Quaternion<T>   Q_B_world = W_R_L * Q_L;

        // --- 4. Antenna position in World frame ---
        Eigen::Matrix<T, 3, 1> offset_T = x_offset.template cast<T>();
        Eigen::Matrix<T, 3, 1> P_ant_world = P_B_world + Q_B_world * offset_T;

        // --- 5. Distances to both anchors (World frame) ---
        Eigen::Matrix<T, 3, 1> A1_T = A1_w.template cast<T>();
        Eigen::Matrix<T, 3, 1> A2_T = A2_w.template cast<T>();

        T dist1 = ceres::sqrt((P_ant_world - A1_T).squaredNorm() + T(1e-8));
        T dist2 = ceres::sqrt((P_ant_world - A2_T).squaredNorm() + T(1e-8));

        // --- 6. Differential residual (Eq. 6) ---
        T diff_meas = T(d1) - T(d2);
        T diff_pred = dist1 - dist2;

        residual[0] = T(sqrt_info) * (diff_meas - diff_pred);

        return true;
    }

    // Factory: creates an AutoDiffCostFunction
    // Parameter block sizes: pose(7), uwb_ext(4)
    static ceres::CostFunction *Create(double d1, double d2,
                                       const Eigen::Vector3d &A1_w,
                                       const Eigen::Vector3d &A2_w,
                                       const Eigen::Vector3d &x_offset,
                                       double sigma_diff)
    {
        return new ceres::AutoDiffCostFunction<UWBDifferentialFunctor, 1, 7, 4>(
            new UWBDifferentialFunctor(d1, d2, A1_w, A2_w,
                                      x_offset, sigma_diff));
    }
};
