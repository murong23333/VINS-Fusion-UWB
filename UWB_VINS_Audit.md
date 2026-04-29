# Technical Audit: UWB Integration in VINS-Fusion

This document provides a comprehensive technical overview of the modifications made to the original VINS-Fusion framework to support UWB-Visual-Inertial fusion. It covers core methodologies, technical implementation details, and mathematical models for academic and developmental reference.

---

## 1. System Architecture Overview
The system extends the standard VINS-Fusion sliding-window estimator by incorporating UWB range measurements as additional constraints. This enables absolute scale recovery and suppresses long-term drift in the VIO.

### Core Components
- **Spatial Alignment**: Estimates a 4-DOF transform between the World (UWB) frame and Local (VIO) frame.
- **Tightly-Coupling**: Direct constraints between visual features and UWB measurements.
- **Topology Constraints**: Differential ranging to mitigate shared NLOS biases.

---

## 2. Mathematical Models & Factors

### A. UWB-Visual Depth Coupling Factor
This factor binds a UWB measurement $d_{meas}$ to a specific visual feature $f$ tracked in the sliding window.

**Residual Equation:**
$$r_{depth} = d_{meas} - \| \mathbf{P}_{f}^{w} - \mathbf{P}_{ant}^{w} \| - b_{uwb}$$

Where:
- $\mathbf{P}_{f}^{w} = \mathbf{W\_T\_L} \cdot \mathbf{L\_T\_B} \cdot \mathbf{B\_T\_C} \cdot \mathbf{P}_{f}^{c}$: Feature position in World frame.
- $\mathbf{P}_{ant}^{w} = \mathbf{W\_T\_L} \cdot \mathbf{L\_T\_B} \cdot \mathbf{x}_{offset}$: UWB antenna position in World frame.
- $b_{uwb}$: UWB ranging bias.
- $\mathbf{W\_T\_L}$: 4-DOF alignment (tx, ty, tz, yaw).

**Implementation**: [uwb_depth_factor.h](file:///f:/catkin_make/src/VINS-Fusion/vins_estimator/src/factor/uwb_depth_factor.h)

### B. UWB Differential Factor
By differencing ranges to two anchors from the same antenna, the common bias (often caused by NLOS or hardware delays) is partially canceled.

**Residual Equation:**
$$r_{diff} = (d_1 - d_2) - (\| \mathbf{P}_{ant}^{w} - \mathbf{A}_1^{w} \| - \| \mathbf{P}_{ant}^{w} - \mathbf{A}_2^{w} \|)$$

Where $\mathbf{A}_1, \mathbf{A}_2$ are anchor positions in the World frame.

**Implementation**: [uwb_diff_factor.h](file:///f:/catkin_make/src/VINS-Fusion/vins_estimator/src/factor/uwb_diff_factor.h)

---

## 3. Key Technical Implementations

### 4-DOF Alignment (para_UwbExt)
Unlike full 6-DOF extrinsic calibration, the system only estimates 4-DOF (`tx, ty, tz, yaw`) because the gravity vector (Pitch/Roll) is already aligned by the IMU in the VIO frame.
- **Z-Axis Only Rotation**: $R_z(yaw)$ is used to transform from Local to World.
- **Source**: `estimator.h: L186`, `parameters.h: L74`.

### Sub-pixel Visual-UWB Association
To link UWB anchors to visual features, the system uses a projection-based matching strategy:
1. Project UWB anchor positions from World $\to$ Camera frame.
2. Search for the nearest visual feature on the normalized image plane within a threshold $\tau$.
3. **Threshold**: $\tau = 0.08$ (configurable in `estimator.h`).
- **Function**: `Estimator::performUwbAssociation()` in `estimator.cpp`.

### Kinematic Excitation Gating
To prevent the alignment parameters from diverging during the stationary phase, the system locks the UWB state until a minimum displacement is observed.
- **Threshold**: Bit displacement $\Delta P > 0.5$ m.
- **Logic**: If not met, `para_UwbExt` and `para_UwbBias` are set as `Constant` in Ceres.
- **Source**: `estimator.cpp: L1191-1201`.
### 3.4 Sliding Window History Buffer (数据一致性保护)
为了应对 UWB 与图像频率不一致及异步读写问题，系统在 `Estimator` 中实现了一个与滑动窗口同步的数据结构：
- **实现方式**: `std::vector<UwbAnchorMeas> uwb_window[WINDOW_SIZE + 1]`。
- **核心逻辑**: 
  - **Snapshot**: 在每一帧处理开始时，将当前时刻最匹配的 UWB 数据存入当前帧索引。
  - **同步滑动**: 在 `slideWindow()` 过程中，使用 `uwb_window[i].swap(uwb_window[i + 1])` 确保 UWB 观测值随图像帧同步移动。
- **目的**: 防止在新数据到达时丢失滑动窗口内旧帧的约束信息，保证优化问题的拓扑结构稳定。

---

## 4. Modified Source Code Map

| Feature | Key Files | Function/Class |
| :--- | :--- | :--- |
| **Optimization** | `estimator.cpp` | `Estimator::optimization()` |
| **State Buffering** | `estimator.h` | `uwb_window`, `uwb_depth_assocs` |
| **Data Sync** | `uwb_tracker.cpp` | `syncAndPublish()` |
| **Association** | `estimator.cpp` | `Estimator::performUwbAssociation()` |
| **Factors** | `factor/*.h` | `UWBStereoDepthFunctor`, `UWBDifferentialFunctor` |

---

## 5. Marginalization Strategy
UWB factors are marginalized alongside visual-inertial factors to maintain the consistency of the sliding window. When `para_Pose[0]` is dropped, the related `UWBStereoDepthFactor` and `UWBDifferentialFactor` are linearized and added to the prior.
- **Location**: `estimator.cpp: L1481-1537`.
