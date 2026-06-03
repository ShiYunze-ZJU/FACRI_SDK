#include "KinematicDecouple/ankle.h"
#include "KinematicDecouple/hip.h"
#include "KinematicDecouple/knee.h"
#include <iostream>


int main()
{
    Ankle ankle;
    Hip hip;
    Knee knee;

    double l_hip_pitch_q = 0.0;
    double l_hip_pitch_qd = 0.0;
    double l_hip_pitch_tau = 0.0;

    // hip.getForwardQVT(l_hip_pitch_q, l_hip_pitch_qd, l_hip_pitch_tau);
    // std::cout << "l_hip_pitch_q: " << l_hip_pitch_q << std::endl;
    // std::cout << "l_hip_pitch_qd: " << l_hip_pitch_qd << std::endl;
    // std::cout << "l_hip_pitch_tau: " << l_hip_pitch_tau << std::endl;
    l_hip_pitch_q = 0.0;
    l_hip_pitch_qd = 0.0;
    l_hip_pitch_tau = 0.0;
    hip.getDecoupleQVT(l_hip_pitch_q, l_hip_pitch_qd, l_hip_pitch_tau);
    std::cout << "l_hip_pitch_q: " << l_hip_pitch_q << std::endl;
    std::cout << "l_hip_pitch_qd: " << l_hip_pitch_qd << std::endl;
    std::cout << "l_hip_pitch_tau: " << l_hip_pitch_tau << std::endl;

    Eigen::Vector4d ankle_q, ankle_qd, ankle_tau;
    ankle_q << 0.0, 0.0, 0.0, 0.0;
    ankle_qd << 0.0, 0.0, 0.0, 0.0;
    ankle_tau << 0.0, 0.0, 0.0, 0.0;
    ankle.getDecoupleQVT(ankle_q, ankle_qd, ankle_tau);
    std::cout << "ankle_q: " << std::endl << ankle_q[0] << " " << ankle_q[1] << " " << ankle_q[2] << " " << ankle_q[3] << std::endl;
    return 0;
}
