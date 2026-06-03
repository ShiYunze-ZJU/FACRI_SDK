#ifndef __KNEE_H__
#define __KNEE_H__

#include <iostream>
#include <vector>
#include <cmath>
#include <eigen3/Eigen/Dense>
#include <utility>

// ================= 数据结构 =================
struct KneeInsKinematicsResult {
    double EHA_Length;  
};

struct KneeForwardMappingResult {
    int count;
    double pitch_rad;
    double J_per_deg;
};

// ================= 类接口 =================
class Knee {
public:
    Knee();

    // IK
    KneeInsKinematicsResult inverse_kinematics(double pitch_rad);

    // Jacobian
    double jacobian_per_deg(double pitch_rad);

    // decouple
    std::pair<double, double> getDecouple(double pitch_rad);

    // FK
    KneeForwardMappingResult forwardKinematics(double EHA_Length_mm);

    // Joint → EHA
    void getDecoupleQVT(double &q,
                        double &vel,
                        double &tau);

    // EHA → Joint
    void getForwardQVT(double &q,
                       double &vel,
                       double &tau);
private:
    double eha_neutral_length = 264.2;  // EHA中立长度，单位：mm
    double offSet_deg = 0.56; // 0.0097738
};

#endif