#include <stdlib.h>
#include <pthread.h>
#include <unistd.h>
#include <cstring>
#include <fcntl.h>
#include <sys/types.h>
#include <signal.h>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <vector>
#include <algorithm>

#include "socketCAN/socketcanunblk.hpp"
#include "socketCAN/socketcanblk.hpp"
#include "EHA/EHA_protocol.hpp"
#include "EMA/EMA_protocol.hpp"
#include "SEENPIN/SEENPIN_protocol.hpp"
#include "LOG/log.hpp"
#include "TAIHU/TAIHU_control.hpp"
#include "RobotCANDevice.hpp"
#include "DAMIAO/DAMIAO_protocol.hpp"
#include "KinematicDecouple/hip.h"
#include "KinematicDecouple/knee.h"
#include "KinematicDecouple/waist.h"
#include "KinematicDecouple/ankle.h"
#include <Eigen/Dense>


#include <csignal>


void test_ema_sync()
{
	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

	std::string config_file = "/home/facri/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
    robot_candevice.enable_devices_all();
	std::cout << "init ok" << std::endl;

	st_motor_cmd zero_tau = {0.0, 0.0, 0.0, 0.0, 0.0};
	st_motor_cmd cmd = {0.0, 0.0, 0.0, 0.0, 0.0};
		cmd.kp = 0.012;
		cmd.kd = 0.0;
	// 交互式控制循环
    std::cout << "\n========================================" << std::endl;
    std::cout << "交互式控制模式" << std::endl;
    std::cout << "输入格式: <电机ID> <目标位置(弧度)>" << std::endl;
    std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
    std::cout << "========================================\n" << std::endl;

    std::string input;
    while (true)
    {
        std::cout << "请输入控制指令: can_fd, motor_id, position, vel, tau, kp, kd" << std::endl;
        std::getline(std::cin, input);

        // 检查退出命令
        if (input == "q" || input == "quit" || input == "exit")
        {
            std::cout << "退出控制循环" << std::endl;
            break;
        }

        // 解析输入: 电机ID 和 位置
        std::istringstream iss(input);
        int can_fd, motor_id;
        float position, vel, tau, kp, kd;
		st_motor_cmd cmd = {0.0, 0.0, 0.0, 0.0, 0.0};

        if (iss >> can_fd >> motor_id >> position >> vel >> tau >> kp >> kd)
        {
            // 验证电机ID是否有效
           
			std::cout << "can_fd: " << can_fd << " " << "控制电机 ID : " << motor_id
						<< ", 目标位置: " << std::fixed << std::setprecision(3)
						<< position << " 弧度" << std::endl;
			cmd.q_des = position;
			cmd.qd_des = vel;
			cmd.tau_ff = tau;
			cmd.kp = kp;
			cmd.kd = kd;
			robot_candevice.set_motor_pvt_command(can_fd, motor_id, &cmd);
			
		}
		sleep(2);

        
		// 获取所有电机位置
        // std::vector<float> positions = robot_candevice.get_position_all();
		// std::unordered_map<int, std::unordered_map<int, st_motor_info*>> *motor_info_all = robot_candevice.get_motor_info_all();
		// for (auto &kv : *motor_info_all) 
		// {
		// 	int can_fd = kv.first;
		// 	for (auto &kv2 : kv.second) 
		// 	{
		// 		int motor_id = kv2.first;
		// 		st_motor_info *motor_info = kv2.second;
		// 		printf("can_fd: %d, motor_id: %d, motor_temp: %f, driver_temp: %f, voltage: %f, current: %f, power: %f\n",
		// 			can_fd, motor_id, motor_info->motor_temp, motor_info->drive_temp, motor_info->voltage, motor_info->current, motor_info->power);
		// 	}
		// }
		// 获取电机状态

    }
}


void test_seenpin_pos_sync()
{
	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

	std::string config_file = "/home/facri/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
    // robot_candevice.enable_devices_all();
	std::cout << "init ok" << std::endl;
	std::string input;
	double position;
	st_motor_cmd cmd;
	st_motor_data mt_data;

	getchar();
	/* 设置为0 */
	// 交互式控制循环
    std::cout << "\n========================================" << std::endl;
    std::cout << "交互式控制模式" << std::endl;
    std::cout << "输入格式: <can name> <电机ID> <position>" << std::endl;
    std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
    std::cout << "========================================\n" << std::endl;
	while (1)
	{
		std::cout << "请输入控制指令: ";
        std::getline(std::cin, input);
		std::istringstream iss(input);
        int can_fd, motor_id = 1;

		std::string can_name = "can0";
        // 检查退出命令
        if (input == "q" || input == "quit" || input == "exit")
        {
            std::cout << "退出控制循环" << std::endl;
            break;
        }
		
		if (iss >> can_name >> motor_id >> position)
        {
            // 验证电机ID是否有效
           
			std::cout   << "控制电机 ID : " << motor_id
						<< ", pos: " << std::fixed << std::setprecision(3)
						<< position << std::endl;
			std::cout << "enter to confirm" << std::endl;
			getchar();
			robot_candevice.enable_device(can_name, motor_id);

			robot_candevice.set_motor_position(can_name, motor_id, position);
		}
		usleep(100000);
		std::cout << "can name: " << can_name << std::endl;
		robot_candevice.get_motor_pvt(can_name, motor_id, &mt_data);
		std::cout << "p: " << mt_data.q << " v: " << mt_data.qd << " t: " << mt_data.tau << std::endl;
    }
	
	robot_candevice.disable_devices_all();
	robot_candevice.close_devices();
}

int test_taihu() {
    std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

	std::string config_file = "/home/facri/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
    // robot_candevice.enable_devices_all();
	std::cout << "init ok" << std::endl;
	std::string input;
	double position;
	st_motor_cmd cmd;
	st_motor_data mt_data;

	getchar();
	/* 设置为0 */
	// 交互式控制循环
    std::cout << "\n========================================" << std::endl;
    std::cout << "交互式控制模式" << std::endl;
    std::cout << "输入格式: <can name> <电机ID> <position>" << std::endl;
    std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
    std::cout << "========================================\n" << std::endl;
	while (1)
	{
		std::cout << "请输入控制指令: ";
        std::getline(std::cin, input);
		std::istringstream iss(input);
        int can_fd, motor_id = 1;

		std::string can_name = "can0";
        // 检查退出命令
        if (input == "q" || input == "quit" || input == "exit")
        {
            std::cout << "退出控制循环" << std::endl;
            break;
        }
		
		if (iss >> can_name >> motor_id >> position)
        {
            // 验证电机ID是否有效
           
			std::cout   << "控制电机 ID : " << motor_id
						<< ", pos: " << std::fixed << std::setprecision(3)
						<< position << std::endl;
			std::cout << "enter to confirm" << std::endl;
			getchar();
			robot_candevice.enable_device(can_name, motor_id);

			robot_candevice.set_motor_position(can_name, motor_id, position);
			robot_candevice.get_taihu_MotorControl(can_name)->send_sync();
		}
		usleep(100000);
		std::cout << "can name: " << can_name << std::endl;
		robot_candevice.get_motor_pvt(can_name, motor_id, &mt_data);
		std::cout << "p: " << mt_data.q << " v: " << mt_data.qd << " t: " << mt_data.tau << std::endl;
    }
}



int change_seenpin_mode()
{
    int fd = -1;
    // std::cout << "enter can device name : such as can0" << std::endl;
    std::string can_dev_name;
    // std::cin >> can_dev_name;
    can_dev_name = "can0";
    int ret = can_init_for_canfd_socketcan(&fd, can_dev_name.c_str(), 1000000);
    if(ret != 0)
    {
        std::cerr << "can init failed, ret: " << ret << std::endl;
        std::cerr << "can device name: " << can_dev_name << std::endl;
        std::cerr << "can fd: " << fd << std::endl;
        std::cerr << "please check if the device is up" << std::endl;
        return -1;
    }
    std::cout << "fd: " << fd << std::endl;
    std::cout << "ret: " << ret << std::endl;

    seenpin::SEENPIN_Control seenpin_ctl(fd);
    seenpin_ctl.add_motor(1);

	seenpin_ctl.get_motor(1)->seenpin_enable_motor();
	seenpin_ctl.get_motor(1)->seenpin_set_heartbeat(0.0);
	seenpin_ctl.get_motor(1)->seenpin_set_reporting(0.0);
	seenpin_ctl.get_motor(1)->seenpin_set_mode(seenpin::PVT_MODE);
	seenpin_ctl.get_motor(1)->seenpin_set_pvt(0, 0.0, 0.0, 0.0, 0.0);

	usleep(100000);
	double pos = seenpin_ctl.get_motor(1)->seenpin_get_position();
	std::cout << "pos: " << pos << std::endl;


	getchar();
	seenpin_ctl.get_motor(1)->seenpin_set_mode(seenpin::PVT_MODE);
    seenpin_ctl.get_motor(1)->seenpin_set_pvt(1, 0.1, 25.2, 0.0, 0.0);
	getchar();


	seenpin_ctl.get_motor(1)->seenpin_disable_motor();
    // std::cout << "if enabled " << seenpin_ctl.get_motor(0x01)->seenpin_is_enable();
    // std::cout << "press enter to confirm !!!" << std::endl;
    
    return 0;
}

int main(void)
{

	// test_damiao_pvt_sync();
	// test_damiao_pos_facri_sync();

	// test_eha_pvt_sync();

	// test_seenpin_sync();

	// test_ema_sync();
	// test_ema_sync2();
	// test_ankle_parrel_series_sync();

	// test_hip_pitch_parrel_serries_sync();
	// test_knee_pitch_parrel_serries_sync();

	// test_semotor_pvt_sync();
	test_seenpin_pos_sync();
	// change_seenpin_mode();
	// test_damiao_node_shake_sync();

	// test_th();

	// change_seenpin_id();
}