#ifndef __WAIST_H__
#define __WAIST_H__

#include <iostream>
#include <vector>
#include <cmath>
#include <eigen3/Eigen/Dense>
#include <utility>



// ================= 数据结构 =================
struct WaistInsKinematicsResult
{
    std::vector<Eigen::Vector3d> r_A;
    std::vector<Eigen::Vector3d> r_C;
    Eigen::Vector2d THETA;
};

struct WaistForwardMappingResult
{
    int count;
    Eigen::Vector2d ankle_joint_ori;     // [pitch, roll]
    std::vector<Eigen::MatrixXd> Jac;    // [J_L2theta, J_theta2L]
};

// ================= 类定义 =================
class Waist
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Waist();

    Eigen::Vector2d calcThetaFromJointAngles(double roll_rad, double pitch_rad) const;

    WaistInsKinematicsResult inverse_kinematics(double q_roll, double q_pitch);

    std::vector<Eigen::MatrixXd> analyticalJacobian(double roll, double pitch) const;

    std::pair<Eigen::Vector2d, std::vector<Eigen::MatrixXd>> getDecouple(double roll, double pitch);


    WaistForwardMappingResult forwardKinematics(const Eigen::Vector2d &thetaRef);

    void getDecoupleQVT(Eigen::VectorXd &q,
                        Eigen::VectorXd &vel,
                        Eigen::VectorXd &tau);

    void getForwardQVT(Eigen::VectorXd &q,
                       Eigen::VectorXd &vel,
                       Eigen::VectorXd &tau);

private:
    Eigen::Matrix3d dR_dpitch(double pitch, double roll) const;
    Eigen::Matrix3d dR_droll(double pitch, double roll) const;
    /* ================= 固定点 ================= */
    const Eigen::Vector3d A1_0{-111,  48.75, 224};
    const Eigen::Vector3d A2_0{-111, -48.75, 224};
    const Eigen::Vector3d C1{-112,  51, -12};
    const Eigen::Vector3d C2{-112, -51, -12};
};


#endif