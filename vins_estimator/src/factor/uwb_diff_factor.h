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
        // --- 1. Parse body pose in Local frame ---
        Eigen::Matrix<T, 3, 1> P_B(pose_body[0], pose_body[1], pose_body[2]);
        Eigen::Quaternion<T>   Q_B(pose_body[6], pose_body[3],
                                   pose_body[4], pose_body[5]);

        // --- 2. Parse W_T_L alignment ---
        Eigen::Matrix<T, 3, 1> W_t_L(uwb_ext[0], uwb_ext[1], uwb_ext[2]);
        T yaw = uwb_ext[3];

        T cos_yaw = ceres::cos(yaw);
        T sin_yaw = ceres::sin(yaw);
        Eigen::Matrix<T, 3, 3> W_R_L;
        W_R_L << cos_yaw, -sin_yaw, T(0),
                 sin_yaw,  cos_yaw, T(0),
                 T(0),     T(0),    T(1);

        // --- 3. Antenna position in World frame ---
        Eigen::Matrix<T, 3, 1> x_off_T(T(x_offset.x()),
                                        T(x_offset.y()),
                                        T(x_offset.z()));
        Eigen::Matrix<T, 3, 1> P_ant_local = Q_B * x_off_T + P_B;
        Eigen::Matrix<T, 3, 1> P_ant_world = W_R_L * P_ant_local + W_t_L;

        // --- 4. Distances to both anchors ---
        Eigen::Matrix<T, 3, 1> A1(T(A1_w.x()), T(A1_w.y()), T(A1_w.z()));
        Eigen::Matrix<T, 3, 1> A2(T(A2_w.x()), T(A2_w.y()), T(A2_w.z()));

        Eigen::Matrix<T, 3, 1> diff1 = P_ant_world - A1;
        Eigen::Matrix<T, 3, 1> diff2 = P_ant_world - A2;

        T dist1 = ceres::sqrt(diff1.squaredNorm() + T(1e-8));
        T dist2 = ceres::sqrt(diff2.squaredNorm() + T(1e-8));

        // --- 5. Differential residual (Eq. 6) ---
        //    (d1 - d2) - (dist1 - dist2)
        //    Shared NLOS bias cancels in the subtraction
        residual[0] = T(sqrt_info) * ((T(d1) - T(d2)) - (dist1 - dist2));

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
