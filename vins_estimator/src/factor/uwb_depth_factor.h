/*******************************************************
 * UWBStereoDepthFactor — Visual-UWB Depth Tight Coupling
 *
 * Ceres AutoDiff functor implementing paper Eq.(5):
 *   r = d_meas - ||P_world - A_world - W_R_B * x_offset|| - b_uwb
 *
 * Optimized variables (parameter blocks):
 *   [0] Body pose in Local frame: [px,py,pz, qx,qy,qz, qw]  (7-dim)
 *   [1] Feature inverse depth:    [inv_dep]                   (1-dim)
 *   [2] UWB 4-DOF alignment W_T_L:[tx,ty,tz,yaw]             (4-dim)
 *   [3] UWB ranging bias:         [b_uwb]                    (1-dim)
 *
 * Constants (stored as members):
 *   d_meas         — raw UWB range measurement
 *   A_world        — anchor position in World frame
 *   x_offset       — UWB antenna offset in Body frame
 *   pts_i          — feature normalized camera coordinates
 *   P_bc, Q_bc     — camera-to-body extrinsic (translation, quaternion)
 *   sigma_uwb      — UWB noise std (for sqrt_info)
 *
 * Author: Jiaqi Cheng
 *******************************************************/

#pragma once

#include <ceres/ceres.h>
#include <Eigen/Dense>

struct UWBStereoDepthFunctor
{
    // Measured range
    double d_meas;

    // Anchor world-frame position
    Eigen::Vector3d A_world;

    // UWB antenna body-frame offset
    Eigen::Vector3d x_offset;

    // Feature normalized coordinates in camera frame [u, v, 1]
    Eigen::Vector3d pts_i;

    // Camera-to-body extrinsic
    Eigen::Vector3d  P_bc;    // translation: body_p_cam
    Eigen::Quaterniond Q_bc;  // rotation:    body_R_cam

    // Information weight (1/sigma)
    double sqrt_info;

    UWBStereoDepthFunctor(double _d_meas,
                          const Eigen::Vector3d &_A_world,
                          const Eigen::Vector3d &_x_offset,
                          const Eigen::Vector3d &_pts_i,
                          const Eigen::Vector3d &_P_bc,
                          const Eigen::Quaterniond &_Q_bc,
                          double _sigma_uwb)
        : d_meas(_d_meas),
          A_world(_A_world),
          x_offset(_x_offset),
          pts_i(_pts_i),
          P_bc(_P_bc),
          Q_bc(_Q_bc),
          sqrt_info(1.0 / _sigma_uwb)
    {
    }

    //  T can be double or ceres::Jet
    template <typename T>
    bool operator()(const T *const pose_body,    // [0]: px,py,pz, qx,qy,qz, qw
                    const T *const inv_dep,       // [1]: inverse depth
                    const T *const uwb_ext,       // [2]: tx,ty,tz,yaw
                    const T *const uwb_bias,      // [3]: b_uwb
                    T *residual) const
    {
        // --- 1. Parse body pose in Local frame (VINS convention) ---
        Eigen::Matrix<T, 3, 1> P_B(pose_body[0], pose_body[1], pose_body[2]);
        Eigen::Quaternion<T>   Q_B(pose_body[6], pose_body[3],
                                   pose_body[4], pose_body[5]);

        // --- 2. Parse W_T_L alignment: [tx, ty, tz, yaw] ---
        Eigen::Matrix<T, 3, 1> W_t_L(uwb_ext[0], uwb_ext[1], uwb_ext[2]);
        T yaw = uwb_ext[3];

        // Rz(yaw): rotation only around gravity-aligned Z axis
        T cos_yaw = ceres::cos(yaw);
        T sin_yaw = ceres::sin(yaw);
        Eigen::Matrix<T, 3, 3> W_R_L;
        W_R_L << cos_yaw, -sin_yaw, T(0),
                 sin_yaw,  cos_yaw, T(0),
                 T(0),     T(0),    T(1);

        // --- 3. Reconstruct feature 3D position in camera frame ---
        //    P_cam = pts_i / inv_dep  (pts_i = [u, v, 1])
        T dep = T(1.0) / inv_dep[0];
        Eigen::Matrix<T, 3, 1> P_cam;
        P_cam << T(pts_i.x()) * dep,
                 T(pts_i.y()) * dep,
                 T(pts_i.z()) * dep;

        // --- 4. Camera → Body → Local → World ---
        //    P_body = Q_bc * P_cam + P_bc
        Eigen::Quaternion<T> Q_bc_T(T(Q_bc.w()), T(Q_bc.x()),
                                    T(Q_bc.y()), T(Q_bc.z()));
        Eigen::Matrix<T, 3, 1> P_bc_T(T(P_bc.x()), T(P_bc.y()), T(P_bc.z()));
        Eigen::Matrix<T, 3, 1> P_body = Q_bc_T * P_cam + P_bc_T;

        //    P_local = Q_B * P_body + P_B
        Eigen::Matrix<T, 3, 1> P_local = Q_B * P_body + P_B;

        //    P_world = W_R_L * P_local + W_t_L
        Eigen::Matrix<T, 3, 1> P_world = W_R_L * P_local + W_t_L;

        // --- 5. Antenna position in World frame ---
        //    P_ant_local = Q_B * x_offset + P_B
        Eigen::Matrix<T, 3, 1> x_off_T(T(x_offset.x()),
                                        T(x_offset.y()),
                                        T(x_offset.z()));
        Eigen::Matrix<T, 3, 1> P_ant_local = Q_B * x_off_T + P_B;
        Eigen::Matrix<T, 3, 1> P_ant_world = W_R_L * P_ant_local + W_t_L;

        // --- 6. Predicted range: True Physical Distance ---
        //    UWB measures distance from Antenna to Anchor.
        //    Sub-pixel association guarantees: Feature ≡ Anchor.
        //    Therefore: predicted = ||P_feature_world - P_antenna_world||
        Eigen::Matrix<T, 3, 1> diff = P_world - P_ant_world;
        T predicted_range = ceres::sqrt(diff.squaredNorm() + T(1e-8));

        // --- 7. Residual ---
        T b = uwb_bias[0];
        residual[0] = T(sqrt_info) * (T(d_meas) - predicted_range - b);

        return true;
    }

    // Factory: creates an AutoDiffCostFunction
    // Parameter block sizes: pose(7), inv_dep(1), uwb_ext(4), uwb_bias(1)
    static ceres::CostFunction *Create(double d_meas,
                                       const Eigen::Vector3d &A_world,
                                       const Eigen::Vector3d &x_offset,
                                       const Eigen::Vector3d &pts_i,
                                       const Eigen::Vector3d &P_bc,
                                       const Eigen::Quaterniond &Q_bc,
                                       double sigma_uwb)
    {
        return new ceres::AutoDiffCostFunction<UWBStereoDepthFunctor, 1, 7, 1, 4, 1>(
            new UWBStereoDepthFunctor(d_meas, A_world, x_offset,
                                      pts_i, P_bc, Q_bc, sigma_uwb));
    }
};
