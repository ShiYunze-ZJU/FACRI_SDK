#ifndef __HIP_H__
#define __HIP_H__

#include <iostream>
#include <vector>
#include <cmath>
#include <eigen3/Eigen/Dense>
#include <utility>

// ================= 结构体 =================
struct HipInsKinematicsResult {
    double EHA_Length;
};

struct HipForwardMappingResult {
    int count;
    double pitch_rad;
    double J_per_deg;
};

// ================= 类定义 =================
class Hip {
public:
    Hip();

    HipInsKinematicsResult inverse_kinematics(double pitch_rad);

    double jacobian_per_deg(double pitch_rad);

    std::pair<double, double> getDecouple(double pitch_rad);

    HipForwardMappingResult forwardKinematics(double EHA_Length_mm);

    void getDecoupleQVT(double &q, double &vel, double &tau);

    void getForwardQVT(double &q, double &vel, double &tau);
private:
    double eha_neutral_length = 264.2;  // EHA中立长度，单位：mm
};

#endif