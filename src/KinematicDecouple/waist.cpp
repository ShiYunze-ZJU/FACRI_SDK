
#include <cmath>
#include <algorithm>
#include <iostream>
#include "KinematicDecouple/waist.h"

using namespace std;




Waist::Waist() {}

// ================= IK =================
Eigen::Vector2d Waist::calcThetaFromJointAngles(double roll, double pitch) const
{
    double sp = sin(pitch), cp = cos(pitch);
    double sr = sin(roll),  cr = cos(roll);

    Eigen::Matrix3d R_pitch;
    R_pitch << cp,0,sp, 0,1,0, -sp,0,cp;

    Eigen::Matrix3d R_roll;
    R_roll << 1,0,0, 0,cr,-sr, 0,sr,cr;

    Eigen::Matrix3d R = R_pitch * R_roll;

    Eigen::Vector3d A1 = R * A1_0;
    Eigen::Vector3d A2 = R * A2_0;

    return {
        (A1 - C1).norm(),
        (A2 - C2).norm()
    };
}

WaistInsKinematicsResult Waist::inverse_kinematics(double roll, double pitch)
{
    WaistInsKinematicsResult res;
    res.THETA = calcThetaFromJointAngles(roll, pitch);

    Eigen::Matrix3d R =
        (Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()).toRotationMatrix()) *
        (Eigen::AngleAxisd(roll,  Eigen::Vector3d::UnitX()).toRotationMatrix());

    res.r_A = {R * A1_0, R * A2_0};
    res.r_C = {C1, C2};

    return res;
}

// ================= Jacobian =================
Eigen::Matrix3d Waist::dR_dpitch(double pitch, double roll) const
{
    double sp = sin(pitch), cp = cos(pitch);

    Eigen::Matrix3d dR_pitch;
    dR_pitch << -sp,0,cp, 0,0,0, -cp,0,-sp;

    double sr = sin(roll), cr = cos(roll);
    Eigen::Matrix3d R_roll;
    R_roll << 1,0,0, 0,cr,-sr, 0,sr,cr;

    return dR_pitch * R_roll;
}

Eigen::Matrix3d Waist::dR_droll(double pitch, double roll) const
{
    double sp = sin(pitch), cp = cos(pitch);

    Eigen::Matrix3d R_pitch;
    R_pitch << cp,0,sp, 0,1,0, -sp,0,cp;

    double sr = sin(roll), cr = cos(roll);

    Eigen::Matrix3d dR_roll;
    dR_roll << 0,0,0, 0,-sr,-cr, 0,cr,-sr;

    return R_pitch * dR_roll;
}

std::vector<Eigen::MatrixXd>
Waist::analyticalJacobian(double roll, double pitch) const
{
    Eigen::MatrixXd J(2,2);

    Eigen::Matrix3d R =
        (Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()).toRotationMatrix()) *
        (Eigen::AngleAxisd(roll,  Eigen::Vector3d::UnitX()).toRotationMatrix());

    Eigen::Vector3d A1 = R * A1_0;
    Eigen::Vector3d A2 = R * A2_0;

    Eigen::Vector3d v1 = A1 - C1;
    Eigen::Vector3d v2 = A2 - C2;

    double L1 = v1.norm();
    double L2 = v2.norm();

    Eigen::Vector3d dA1_dpitch = dR_dpitch(pitch, roll) * A1_0;
    Eigen::Vector3d dA1_droll  = dR_droll(pitch, roll)  * A1_0;
    Eigen::Vector3d dA2_dpitch = dR_dpitch(pitch, roll) * A2_0;
    Eigen::Vector3d dA2_droll  = dR_droll(pitch, roll)  * A2_0;

    J(0,0) = v1.dot(dA1_dpitch) / L1;
    J(0,1) = v1.dot(dA1_droll)  / L1;
    J(1,0) = v2.dot(dA2_dpitch) / L2;
    J(1,1) = v2.dot(dA2_droll)  / L2;

    return {J.inverse(), J};
}
std::pair<Eigen::Vector2d, std::vector<Eigen::MatrixXd>>
Waist::getDecouple(double roll, double pitch)
{
    auto kin = inverse_kinematics(roll, pitch);
    auto jac = analyticalJacobian(roll, pitch);
    return {kin.THETA, jac};
}
// ================= FK =================
WaistForwardMappingResult
Waist::forwardKinematics(const Eigen::Vector2d &thetaRef)
{
    Eigen::Vector2d xk(0,0);
    Eigen::Vector2d err(10,10);
    std::vector<Eigen::MatrixXd> jac;

    int cnt = 0;

    while (err.norm() > 1e-4 && cnt < 100)
    {
        auto kin = inverse_kinematics(xk[1], xk[0]);
        jac = analyticalJacobian(xk[1], xk[0]);

        err = thetaRef - kin.THETA;
        xk += jac[0] * err;

        cnt++;
    }

    return {cnt, xk, jac};
}

// ================= QVT =================

/**
 * q: 2d vector, [roll, pitch]
 * vel: 2d vector, [roll_vel, pitch_vel]
 * tau: 2d vector, [roll_torque, pitch_torque]
 */
void Waist::getDecoupleQVT(Eigen::VectorXd &q,
                              Eigen::VectorXd &vel,
                              Eigen::VectorXd &tau)
{
    auto ret = getDecouple(q[0], q[1]);

    q = ret.first;

    vel = ret.second[1] * vel;

    tau = ret.second[1].transpose() * tau;
}

/**
 * q: 2d vector, [roll, pitch]
 * vel: 2d vector, [roll_vel, pitch_vel]
 * tau: 2d vector, [roll_torque, pitch_torque]
 */
void Waist::getForwardQVT(Eigen::VectorXd &q,
                             Eigen::VectorXd &vel,
                             Eigen::VectorXd &tau)
{
    auto fk = forwardKinematics(q);
    q = fk.ankle_joint_ori;
    vel = fk.Jac[0] * vel;
    tau = fk.Jac[0].transpose() * tau;
}