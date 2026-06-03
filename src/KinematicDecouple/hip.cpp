
#include <cmath>
#include <algorithm>
#include <iostream>

#include "KinematicDecouple/hip.h"

using namespace std;

 
// ================= 工具函数 =================
static double deg2rad(double deg) { return deg * M_PI / 180.0; }
static double rad2deg(double rad) { return rad * 180.0 / M_PI; }

// ================= IK: pitch(deg) -> 长度(mm) =================
static double computeEHA_Length(double pitch_deg)
{
    double theta_rad = deg2rad(pitch_deg);

    const double C_cos = 0.7679;
    const double C1 = 70828.52;
    const double C2 = 26139.72;
    const double C3 = 2.6996;
    const double C4 = 6050.0;
    const double C5 = 4840.0;
    const double C7 = 110.0;
    const double C8 = 4961.0;
    const double C9 = 3365.0;
    const double C10 = 100.0;

    double cos_val = cos(C_cos + theta_rad);
    double sqrt_term = sqrt(C8 - C5 * cos_val);

    double acos1_arg = (C4 - C5 * cos_val) / (C7 * sqrt_term);
    acos1_arg = clamp(acos1_arg, -1.0, 1.0);
    double acos1 = acos(acos1_arg);

    double acos2_arg = (C9 - C5 * cos_val) / (C10 * sqrt_term);
    acos2_arg = clamp(acos2_arg, -1.0, 1.0);
    double acos2 = acos(acos2_arg);

    double inner_cos_arg = 2 * M_PI - C3 - acos1 - acos2;
    double inner = C1 - C2 * cos(inner_cos_arg);

    if (inner < 0) inner = 0;
    return sqrt(inner);
}

// ================= FK: 长度(mm) -> pitch(rad) =================
static double computePitchFromLength(double L_mm)
{
    const double L2 = L_mm * L_mm;

    const double C1 = 70828.52;
    const double C2 = 26139.72;
    const double C4 = 6050.0;
    const double C5 = 5500.0;
    const double C7 = 110.0;
    const double C8 = 5525.0;
    const double C9 = 3365.0;
    const double C10 = 88.0;

    double alpha = acos(clamp(-25990.48 / 28753.70, -1.0, 1.0));

    double beta = acos(clamp((C1 - L2) / C2, -1.0, 1.0));

    double phi = 2 * M_PI - alpha - beta;

    double cos_phi = cos(phi);
    double sqrt_term = sqrt(C8 - C5 * cos_phi);

    double acos1 = acos(clamp((C4 - C5 * cos_phi) / (C7 * sqrt_term), -1.0, 1.0));
    double acos2 = acos(clamp((C9 - C5 * cos_phi) / (C10 * sqrt_term), -1.0, 1.0));

    double theta_deg = rad2deg(acos1 + acos2) - 44;
    return deg2rad(theta_deg);
}

// ================= 雅可比: dLength/dPitch (mm/deg) =================
static double computeJacobian_per_deg(double pitch_deg, double h = 1e-5)
{
    double f_plus  = computeEHA_Length(pitch_deg + h);
    double f_minus = computeEHA_Length(pitch_deg - h);
    return (f_plus - f_minus) / (2 * h);
}

// ================= 类实现 =================
Hip::Hip() {}


    HipInsKinematicsResult Hip::inverse_kinematics(double pitch_rad) {
        return { computeEHA_Length(rad2deg(pitch_rad)) };
    }

    double Hip::jacobian_per_deg(double pitch_rad) {
        return computeJacobian_per_deg(rad2deg(pitch_rad));
    }

    std::pair<double, double> Hip::getDecouple(double pitch_rad) {
        double L = inverse_kinematics(pitch_rad).EHA_Length;
        double J = jacobian_per_deg(pitch_rad);
        return { L, J };
    }

    HipForwardMappingResult Hip::forwardKinematics(double L) {
        double pitch_rad = computePitchFromLength(L);
        double J = computeJacobian_per_deg(rad2deg(pitch_rad));
        return { 0, pitch_rad, J };
    }


/**
 * q: double, hip_pitch_rad，输入弧度，返回长度m
 * vel: double, hip_pitch_vel，输入速度rad/s，返回速度度m/s
 * tau: double, hip_pitch_torque, 输入扭矩Nm，返回力N
 */
// 关节 -> 执行器
   // 关节 -> 执行器
    void Hip::getDecoupleQVT(double &q, double &vel, double &tau) {
        q = -q + (9.22 * M_PI / 180.0);          // 映射到解算坐标系
        auto [L, J] = getDecouple(q);            // L:mm, J:mm/deg

        double vel_deg = vel * 180.0 / M_PI;     // rad/s -> deg/s

        q   = (L - eha_neutral_length) / 1000.0; // mm -> m（相对中立）

        // 修正：考虑 d(θ_solver)/dt = - d(θ_urdf)/dt
        vel = -J * vel_deg / 1000.0;              // mm/s -> m/s，加上负号

        // 修正：虚功原理 F = - τ / (dL/dθ_solver)，单位换算后加负号
        tau = -tau * 1000.0 * M_PI / (180.0 * J);
    }

    // 执行器 -> 关节
    void Hip::getForwardQVT(double &q, double &vel, double &tau) {
        q   = q   * 1000.0 + eha_neutral_length; // m -> mm（绝对长度）
        vel = vel * 1000.0;                      // m/s -> mm/s

        auto fwd = forwardKinematics(q);
        double J = fwd.J_per_deg;                // mm/deg

        if (fabs(J) < 1e-6) {
            cerr << "Warning: Jacobian near zero!" << endl;
        }

        // URDF 角度映射
        q = (9.22 * M_PI / 180.0) - fwd.pitch_rad;

        double vel_deg = vel / J;                // mm/s -> deg/s（解算坐标系）
        // 修正：θ_urdf = offset - θ_solver，所以角速度反向
        vel = -vel_deg * M_PI / 180.0;            // deg/s -> rad/s

        // 修正：τ = - F * dL/dθ_solver，单位换算后加负号
        tau = -tau * J * 180.0 / (1000.0 * M_PI);
    }