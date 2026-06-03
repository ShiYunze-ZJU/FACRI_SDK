#include "../include/RobotCANDevice.hpp"
#include "KinematicDecouple/ankle.h"
#include "KinematicDecouple/hip.h"
#include "KinematicDecouple/knee.h"
#include <iostream>
#include <string>
#include <fstream>

int main() {
    std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
    std::ofstream out_file("/home/yzt/Documents/facri_dof_offset.txt");

    out_file << "dof 表示: 左腿[0-5], 分别对应 hip_roll, hip_yaw, hip_pitch, knee_pitch, ankle_pitch, ankle_roll" << std::endl;
    out_file << "dof 表示: 左腿[6-11], 分别对应 hip_roll, hip_yaw, hip_pitch, knee_pitch, ankle_pitch, ankle_roll" << std::endl;
    out_file << "motor pos 代表当前电机实际读取的位置" << std::endl;
    out_file << "pos_offset 代表当前电机实际读取的位置与理论位置的差值" << std::endl;
    out_file << "实际使用： motor_pos = theory_pos + pos_offset, theory_pos 是 URDF 中定义的位置，也就是算法计算的位置" << std::endl;
    out_file << "------------------------------------------------------------------------------------------------------------" << std::endl;

    RobotCANDevice robot_candevice(config_file);
    Ankle ankle;
    Hip hip;
    Knee knee;
    double theory_pos[12] = {0.0};
    double hip_pitch_q = 0.0, hip_pitch_qd = 0.0, hip_pitch_tau = 0.0;
    double knee_pitch_q = 0.0, knee_pitch_qd = 0.0, knee_pitch_tau = 0.0;
    Eigen::Vector4d ankle_q, ankle_qd, ankle_tau;
    ankle_q << 0.0, 0.0, 0.0, 0.0;
    ankle_qd << 0.0, 0.0, 0.0, 0.0;
    ankle_tau << 0.0, 0.0, 0.0, 0.0;

    hip.getDecoupleQVT(hip_pitch_q, hip_pitch_qd, hip_pitch_tau);
    knee.getDecoupleQVT(knee_pitch_q, knee_pitch_qd, knee_pitch_tau);
    ankle.getDecoupleQVT(ankle_q, ankle_qd, ankle_tau);

    theory_pos[0] = 0.0;
    theory_pos[1] = 0.0;
    theory_pos[2] = hip_pitch_q;
    theory_pos[3] = knee_pitch_q;
    theory_pos[4] = ankle_q[0];
    theory_pos[5] = ankle_q[1];

    theory_pos[6] = 0.0;
    theory_pos[7] = 0.0;
    theory_pos[8] = hip_pitch_q;
    theory_pos[9] = knee_pitch_q;
    theory_pos[10] = ankle_q[2];
    theory_pos[11] = ankle_q[3];
    
    robot_candevice.enable_devices_all();
	std::cout << "init ok" << std::endl;
    st_motor_data motor_data;
    st_motor_cmd zero_motor_cmd;
    zero_motor_cmd.q_des = 0.0;
    zero_motor_cmd.qd_des = 0.0;
    zero_motor_cmd.tau_ff = 0.0;
    zero_motor_cmd.kp = 0.0;
    zero_motor_cmd.kd = 0.0;

    
    if (!out_file.is_open()) 
    {
        std::cerr << "Failed to open dof_offset.txt for writing" << std::endl;
        return 1;
    }
    out_file << "dof, motor_pos, pos_offset" << std::endl;

    for(int i = 0; i < robot_candevice.get_dof(); i++)
    {
        robot_candevice.set_dof_pvt_command(i, &zero_motor_cmd);
    }

    sleep(3);
    for(int i = 0; i < robot_candevice.get_dof(); i++)
    {
        robot_candevice.get_dof_pvt(i, &motor_data);
        double motor_pos = motor_data.q;
        double pos_offset = motor_data.q - theory_pos[i];

        std::cout << "dof " << i << " motor_pos: " << motor_pos << " pos_offset: " << pos_offset << std::endl;
        out_file << i << ", " << motor_pos << ", " << pos_offset << std::endl;
    }

    out_file.close();
    std::cout << "Data saved to dof_offset.txt" << std::endl;

    robot_candevice.disable_devices_all();
    return 0;
}


