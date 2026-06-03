
#include <cmath>
#include <algorithm>
#include <iostream>

#include "KinematicDecouple/knee.h"


 
using namespace std;
#define offSet_deg 0.56  // 0.0097738 rad

// ================= 内部工具函数 =================
static double deg2rad(double deg) { return deg * M_PI / 180.0; }
static double rad2deg(double rad) { return rad * 180.0 / M_PI; }

// ================= IK =================
static double computeEHA_Length(double pitch_deg) {
    double theta_rad = deg2rad(pitch_deg);

    const double C_cos = 3.4034;
    const double C1 = 70828.52;
    const double C2 = 26139.72;
    const double C3 = 2.6996;
    const double C4 = 6050.0;
    const double C5 = 4840.0;
    const double C7 = 110.0;
    const double C8 = 4961.0;
    const double C9 = 3365.0;
    const double C10 = 100.0;

    double cos_val = cos(C_cos - theta_rad);
    double sqrt_term = sqrt(C8 - C5 * cos_val);

    double acos1 = acos(std::clamp((C4 - C5 * cos_val) / (C7 * sqrt_term), -1.0, 1.0));
    double acos2 = acos(std::clamp((C9 - C5 * cos_val) / (C10 * sqrt_term), -1.0, 1.0));

    double inner_cos_arg = 2 * M_PI - C3 - acos1 - acos2;
    double inner = C1 - C2 * cos(inner_cos_arg);

    if (inner < 0) inner = 0;
    return sqrt(inner);
}

// ================= FK =================
static double computePitchFromLength(double L_mm) {
    const double L2 = L_mm * L_mm;

    const double C1 = 70828.52;
    const double C2 = 26139.72;
    const double C4 = 6050.0;
    const double C5 = 5500.0;
    const double C7 = 110.0;
    const double C8 = 5525.0;
    const double C9 = 3365.0;
    const double C10 = 88.0;

    double alpha = acos(std::clamp(-25990.48 / 28753.70, -1.0, 1.0));
    double beta  = acos(std::clamp((C1 - L2) / C2, -1.0, 1.0));

    double phi = 2 * M_PI - alpha - beta;

    double cos_phi = cos(phi);
    double sqrt_term = sqrt(C8 - C5 * cos_phi);

    double acos1 = acos(std::clamp((C4 - C5 * cos_phi) / (C7 * sqrt_term), -1.0, 1.0));
    double acos2 = acos(std::clamp((C9 - C5 * cos_phi) / (C10 * sqrt_term), -1.0, 1.0));

    double theta_deg = 195.0 - rad2deg(acos1 + acos2);
    return deg2rad(theta_deg);
}

// ================= Jacobian =================
static double computeJacobian_per_deg(double pitch_deg, double h = 1e-5) {
    return (computeEHA_Length(pitch_deg + h) -
            computeEHA_Length(pitch_deg - h)) / (2 * h);
}






// ================= 类实现 =================
// ================= 类实现 =================
Knee::Knee() {}

KneeInsKinematicsResult Knee::inverse_kinematics(double pitch_rad) {
    return {computeEHA_Length(rad2deg(pitch_rad))};
}

double Knee::jacobian_per_deg(double pitch_rad) {
    return computeJacobian_per_deg(rad2deg(pitch_rad));
}

std::pair<double, double> Knee::getDecouple(double pitch_rad) {
    return { inverse_kinematics(pitch_rad).EHA_Length,
             jacobian_per_deg(pitch_rad) };
}

KneeForwardMappingResult Knee::forwardKinematics(double L) {
    double pitch_rad = computePitchFromLength(L);
    double J = computeJacobian_per_deg(rad2deg(pitch_rad));
    return {0, pitch_rad, J};
}


/**
 * 逆运动学：关节空间 -> 作动器空间
 * q:   输入关节角(rad)，输出作动器长度(m)
 * vel: 输入关节角速度(rad/s)，输出作动器线速度(m/s)
 * tau: 输入关节力矩(Nm)，输出作动器力(N)
 * 
 * 映射关系：
 *   θ_act = C - θ_joint - offset
 *   L = f(θ_act)
 *   v = -J * ω_joint
 *   F = -τ / J
 */

// ============ 关键函数：关节 ↔ EHA 映射（已修正速度和力矩） ============
void Knee::getDecoupleQVT(double &q, double &vel, double &tau) {
    // 输入 q: 关节角 (rad, URDF 范围[-2°,78°])
    // 输入 vel: 关节角速度 (rad/s)
    // 输入 tau: 关节力矩 (Nm)

    // 1. 角度映射：URDF角度 → 公式角度
    q = (158.0 * M_PI / 180.0) - q;          // 158° - q_urdf
    q = q - ((offSet_deg * M_PI) / 180.0);  // 减去偏置

    // 2. 计算长度 L(mm) 和雅可比 J = dL/dθ_formula (mm/deg)
    auto [L, J] = getDecouple(q);

    // 3. 速度映射：dL/dt = dL/dq_urdf * dq_urdf/dt
    //    dq_urdf/dt (rad/s) → deg/s
    double vel_deg = vel * 180.0 / M_PI;
    //    链条导数：dL/dq_urdf = -J * (180/π)  (mm/rad) 
    //    但这里分步计算更清晰：先得到 mm/s，再转为 m/s
    //    注意负号！因为 θ_formula = 158° - q_urdf - offset
    vel = -J * vel_deg / 1000.0;   // 带负号的转换，得到 m/s

    // 4. 位置映射：EHA 长度 (m) = (L - 中立长度) / 1000
    q = (L - eha_neutral_length) / 1000.0;   // mm → m

    // 5. 力矩映射：由虚功原理 τ·δq = F·δL
    //    dL/dq_urdf (m/rad) = -J * (180 / (1000π))
    double dL_dq_urdf = J * 180.0 / (1000.0 * M_PI);  // 绝对值 (m/rad)
    tau = -tau / dL_dq_urdf;  // F = -τ / (dL/dq_urdf)，负号来自导数
}

void Knee::getForwardQVT(double &q, double &vel, double &tau) {
    // 输入 q: EHA 长度 (m)，相对于中立位置
    // 输入 vel: EHA 线速度 (m/s)
    // 输入 tau: EHA 力 (N)

    // 1. 长度转换为 mm，并加上中立长度，得到真实的 L(mm)
    q   = q * 1000.0 + eha_neutral_length;
    vel = vel * 1000.0;   // m/s → mm/s

    // 2. 正运动学：L → 关节角 (rad, 公式角度) 及雅可比 J (mm/deg)
    auto fwd = forwardKinematics(q);
    double J = fwd.J_per_deg;

    if (fabs(J) < 1e-6) {
        std::cerr << "Warning: Jacobian near zero!" << std::endl;
    }

    // 3. 速度映射：θ_formula 的角速度 (deg/s) = dθ_formula/dL * dL/dt
    //    dθ_formula/dL = 1/J (deg/mm)
    double vel_deg = -vel / J;          // 负号来自导数关系
    vel = vel_deg * M_PI / 180.0;      // deg/s → rad/s (URDF 角速度)

    // 4. 角度映射：公式角度 → URDF 角度
    q = fwd.pitch_rad + ((offSet_deg * M_PI) / 180.0);
    q = (158.0 * M_PI / 180.0) - q;    // 回到 URDF 范围

    // 5. 力矩映射：τ = F * dL/dq_urdf，注意 dL/dq_urdf = -J * 180/(1000π)
    double dL_dq_urdf = J * 180.0 / (1000.0 * M_PI);  // 绝对值 (m/rad)
    tau = -tau * dL_dq_urdf;           // τ = -F * dL/dq_urdf
}