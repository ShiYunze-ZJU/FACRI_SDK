#ifndef __ANKLE_H__
#define __ANKLE_H__

#include <iostream>
#include <vector>
#include <cmath>
#include <eigen3/Eigen/Dense>

using namespace std;

struct AnkleInsKinematicsResult
{
    std::vector<Eigen::Vector3d> r_A;
    std::vector<Eigen::Vector3d> r_B;
    std::vector<Eigen::Vector3d> r_C;
    std::vector<Eigen::Vector3d> r_bar;
    std::vector<Eigen::Vector3d> r_rod;
    Eigen::Vector2d THETA;
};

struct AnkleForwardMappingResult
{
    int count;
    Eigen::Vector2d ankle_joint_ori;
    std::vector<Eigen::MatrixXd> Jac;
};

class Ankle
{
public:
   // EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Ankle() ;
    void printVector3d(const Eigen::Vector3d &vec);

    void printKinematicsResult(const AnkleInsKinematicsResult &result);
    Eigen::Vector2d calcThetaFromJointAngles(double roll_rad, double pitch_rad, bool leftLegFlag) const;
    AnkleInsKinematicsResult inverse_kinematics(double q_roll, double q_pitch, bool leftLegFlag);
    static double calculate_f1(double x_deg, double y_deg);
    static double calculate_f2(double x_deg, double y_deg);
    // std::vector<Eigen::MatrixXd> jacobian(const std::vector<Eigen::Vector3d> &r_C, const std::vector<Eigen::Vector3d> &r_bar,
    //                                       const std::vector<Eigen::Vector3d> &r_rod, double q_pitch);
    std::vector<Eigen::MatrixXd> jacobian(double roll, double pitch, bool leftLegFlag);
    std::vector<Eigen::MatrixXd> jacobian(const std::vector<Eigen::Vector3d> &r_C,
                                          const std::vector<Eigen::Vector3d> &r_bar,
                                          const std::vector<Eigen::Vector3d> &r_rod,
                                          double q_pitch);
    std::pair<Eigen::Vector2d, std::vector<Eigen::MatrixXd>> getDecouple(double roll, double pitch, bool leftLegFlag);

    AnkleForwardMappingResult forwardKinematics(const Eigen::Vector2d &thetaRef, bool leftLegFlag);

    void getDecoupleTorque(Eigen::Matrix<double, -1, 1> &tau, Eigen::Matrix<double, -1, 1> &q); // 实机
    
    void getDecoupleQVT(Eigen::Vector4d &q, Eigen::Vector4d &vel, Eigen::Vector4d &tau);
    void getForwardQVT(Eigen::Vector4d &q, Eigen::Vector4d &vel, Eigen::Vector4d &tau);

private:
    const double c_l_pitch_offset_rad =  -0.1979;  /* urdf 零位和脚踝坐标系的偏差 弧度  0.1979 */ 
    const double c_r_pitch_offset_rad =  -0.1979;  /* urdf 零位和脚踝坐标系的偏差 弧度 */
    const double c_l_roll_offset_rad = 0.0;      /* urdf 零位和脚踝坐标系的偏差 弧度 */
    const double c_r_roll_offset_rad = 0.0;      /* urdf 零位和脚踝坐标系的偏差 弧度 */



     const double motor_l_up_offset_rad =  0.19017;   
     const double motor_l_down_offset_rad = -0.19162;   

     const double motor_r_up_offset_rad =  -0.19017;   
     const double motor_r_down_offset_rad = 0.19162;     
};


 

#endif