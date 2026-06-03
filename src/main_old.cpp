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


void test_taihu_sync(void)
{
	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
    robot_candevice.enable_devices_all();

	// 交互式控制循环
    std::cout << "\n========================================" << std::endl;
    std::cout << "交互式控制模式" << std::endl;
    std::cout << "输入格式: <电机ID> <目标位置(弧度)>" << std::endl;
    std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
    std::cout << "========================================\n" << std::endl;

    std::string input;
    while (true)
    {
        std::cout << "请输入控制指令: ";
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
        float position;

        if (iss >> can_fd >> motor_id >> position)
        {
            // 验证电机ID是否有效
           
			std::cout << "can_fd: " << can_fd << " " << "控制电机 ID : " << motor_id
						<< ", 目标位置: " << std::fixed << std::setprecision(3)
						<< position << " 弧度" << std::endl;
			robot_candevice.set_motor_position(can_fd, motor_id, position);
            
        }
        else
        {
            std::cout << "输入格式错误! 请使用: <电机ID> <目标位置(弧度)>" << std::endl;
            std::cout << "例如: 1 0.5" << std::endl;
        }
		// 获取所有电机位置
        std::vector<float> positions = robot_candevice.get_position_all();
    }
	robot_candevice.disable_devices_all();

}


// void test_eha_id(void)
// {
// 	int fd1;
// 	int ret = can_init_for_unblk_socketcan(&fd1, "can0", 1000000);
// 	if (ret != 0) 
// 	{
// 		LOG_ERROR("################### ret : %d ####################\n", ret);
// 		exit(1);
// 	} else {
// 		printf("(%s --> %d) socketcan is created successfull. \n", "can0", fd1);
// 	}
// 	int motor_id = eha_query_motor_id(fd1);
// 	if (motor_id < 0) {
// 		LOG_ERROR("motor_id : %d\n", motor_id);
// 		exit(1);
// 	}

// 	printf("#case2 PASS : motor id : %d\n", motor_id);

// 	getchar();
// 	std::cout << "reset motor id 0x01 to 0x0b ..." << std::endl;
// 	ret = eha_set_motor_id(fd1, 0x01, 0x0b);
// 	if (ret == 0) 
// 	{
// 		printf("#case3 PASS: set can0 ID: 0x01 into 0x0b OK\n");
// 	} else 
// 	{
// 		LOG_ERROR("ret : %d\n", ret);
// 		exit(1);
// 	}

// 	getchar();
// 	std::cout << "reset motor id 0x02 to 0x0a ..." << std::endl;
// 	ret = eha_set_motor_id(fd1, 0x02, 0x0a);
// 	if (ret == 0) 
// 	{
// 		printf("#case3 PASS: set can0 ID: 0x02 into 0x0a OK\n");
// 	} else 
// 	{
// 		LOG_ERROR("ret : %d\n", ret);
// 		exit(1);
// 	}
// }


void test_eha_position(void)
{
	int fd1;
	int ret = can_init_for_unblk_socketcan(&fd1, "can0", 1000000);
	if (ret != 0) 
	{
		LOG_ERROR("################### ret : %d ####################\n", ret);
		exit(1);
	} else {
		printf("(%s --> %d) socketcan is created successfull. \n", "can0", fd1);
	}

}

void test_eha_sync()
{
	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
    robot_candevice.enable_devices_all();
	std::cout << "init ok" << std::endl;

	st_motor_cmd zero_tau = {0.0, 0.0, 0.0, 0.0, 0.0};
	robot_candevice.set_motor_pvt_command(3, 0x01, &zero_tau);
	robot_candevice.set_motor_pvt_command(3, 0x02, &zero_tau);


	/* 设置为0 */
	robot_candevice.set_motor_position(3, 0x01, 0);
	robot_candevice.set_motor_position(3, 0x02, 0);
	int cnt = 1;
	while (1)
	{
		if(cnt % 2 == 0)
		{
			robot_candevice.set_motor_position(3, 0x01, -0.020);
			usleep(500000);
			robot_candevice.set_motor_position(3, 0x02, -0.015);
		}
		else
		{
			robot_candevice.set_motor_position(3, 0x01, 0.020);
			usleep(500000);
			robot_candevice.set_motor_position(3, 0x02, 0.020);
		}
		sleep(3);
		cnt++;

	}

	// 交互式控制循环
    std::cout << "\n========================================" << std::endl;
    std::cout << "交互式控制模式" << std::endl;
    std::cout << "输入格式: <电机ID> <目标位置(弧度)>" << std::endl;
    std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
    std::cout << "========================================\n" << std::endl;

    std::string input;
    while (true)
    {
        std::cout << "请输入控制指令: ";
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
        float position;
		
		
        if (iss >> can_fd >> motor_id >> position)
        {
            // 验证电机ID是否有效
           
			std::cout << "can_fd: " << can_fd << " " << "控制电机 ID : " << motor_id
						<< ", 目标位置: " << std::fixed << std::setprecision(3)
						<< position << " 米" << std::endl;
			robot_candevice.set_motor_position(can_fd, motor_id, position);
			// robot_candevice.set_motor_pvt_command(can_fd, motor_id, &cmd);
			// motor_data_pvt_all = robot_candevice.get_motor_data_all();
        }
        else
        {
            std::cout << "输入格式错误! 请使用: <电机ID> <目标位置(弧度)>" << std::endl;
            std::cout << "例如: 1 0.5" << std::endl;
        }
		// 获取所有电机位置
        std::vector<float> positions = robot_candevice.get_position_all();
    }
}

void test_eha_pvt_sync()
{
	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
    robot_candevice.enable_devices_all();
	std::cout << "init ok" << std::endl;
	std::string input;

	/* 设置为0.01 */
	// robot_candevice.set_motor_position(3, 0x01, 0.01);
	// robot_candevice.set_motor_position(3, 0x0c, 0.01);


	st_motor_cmd zero_tau = {0.0, 0.0, 0.0, 0.0, 0.0};

	st_motor_cmd cmd = {0.0, 0.0, 0.0, 0.0, 0.0};
	// robot_candevice.set_motor_pvt_command(3, 0x01, &zero_tau);
	// robot_candevice.set_motor_pvt_command(3, 0x02, &zero_tau);

	sleep(2);
	// motor_data_pvt_all = robot_candevice.get_motor_data_all();
	// for (auto &kv : *motor_data_pvt_all) {
    //     int can_fd = kv.first;
    //     for (auto &kv2 : kv.second) {
    //         int motor_id = kv2.first;
    //         st_motor_data *motor_data = kv2.second;
    //         printf("can_fd: %d, motor_id: %d, pos: %f, qd: %f, tau: %f\n",
    //                can_fd, motor_id, motor_data->q, motor_data->qd, motor_data->tau);
    //     }
    // }
	getchar();
	/* 设置为0 */
	// 交互式控制循环
    std::cout << "\n========================================" << std::endl;
    std::cout << "交互式控制模式" << std::endl;
    std::cout << "输入格式: <can fd> <电机ID> <kp> <kd> <q> <dq> <tau>" << std::endl;
    std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
    std::cout << "========================================\n" << std::endl;
	while (1)
	{
		std::cout << "请输入控制指令: ";
        std::getline(std::cin, input);
		std::istringstream iss(input);
        int can_fd, motor_id;
        // 检查退出命令
        if (input == "q" || input == "quit" || input == "exit")
        {
            std::cout << "退出控制循环" << std::endl;
            break;
        }
		
		if (iss >> can_fd >> motor_id >> cmd.kp >> cmd.kd >> cmd.q_des >> cmd.qd_des >> cmd.tau_ff)
        {
            // 验证电机ID是否有效
           
			std::cout << "can_fd: " << can_fd << " " << "控制电机 ID : " << motor_id
						<< ", kp: " << std::fixed << std::setprecision(3)
						<< cmd.kp << " " << "kd: " << std::fixed << std::setprecision(3)
						<< cmd.kd << " " << "q_des: " << std::fixed << std::setprecision(3)
						<< cmd.q_des << " " << "qd_des: " << std::fixed << std::setprecision(3)
						<< cmd.qd_des << " " << "tau_ff: " << std::fixed << std::setprecision(3)
						<< cmd.tau_ff << std::endl;
			std::cout << "enter to confirm" << std::endl;
			getchar();
			robot_candevice.set_motor_pvt_command(can_fd, motor_id, &cmd);
		}
	}
	robot_candevice.disable_devices_all();
	robot_candevice.close_devices();
	
}


void test_ema_eha_sync()
{
	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
    robot_candevice.enable_devices_all();
	std::cout << "init ok" << std::endl;

	st_motor_cmd zero_tau = {0.0, 0.0, 0.0, 0.0, 0.0};
	robot_candevice.set_motor_pvt_command(3, 0x01, &zero_tau);
	robot_candevice.set_motor_pvt_command(3, 0x02, &zero_tau);
	

	/* 设置为0 */
	robot_candevice.set_motor_position(3, 0x01, 0);
	robot_candevice.set_motor_position(3, 0x02, 0);
	int cnt = 1;
	std::vector<st_motor_cmd> cmds(4);
	cmds[0] = zero_tau;	
	cmds[1] = zero_tau;
	cmds[2] = zero_tau;
	cmds[3] = zero_tau;
	cmds[0].kp = 0.003;
	cmds[1].kp = 0.012;
	cmds[2].kp = 0.0008;
	cmds[3].kp = 0.0006;

	while (1)
	{
		if(cnt % 2 == 0)
		{
			robot_candevice.set_motor_position(3, 0x01, -0.020);
			usleep(500000);
			robot_candevice.set_motor_position(3, 0x02, -0.015);
			cmds[0].q_des = 0.1;
			robot_candevice.set_motor_pvt_command(4, 0x01, &cmds[0]);

			cmds[1].q_des = 0.7;
			robot_candevice.set_motor_pvt_command(4, 0x02, &cmds[1]);

			cmds[2].q_des = 0.5;
			robot_candevice.set_motor_pvt_command(4, 0x03, &cmds[2]);

			
		}
		else
		{
			robot_candevice.set_motor_position(3, 0x01, 0.020);
			usleep(500000);
			robot_candevice.set_motor_position(3, 0x02, 0.020);
			cmds[0].q_des = -0.1;
			robot_candevice.set_motor_pvt_command(4, 0x01, &cmds[0]);

			cmds[1].q_des = 0;
			robot_candevice.set_motor_pvt_command(4, 0x02, &cmds[1]);

			cmds[2].q_des = 0.2;
			robot_candevice.set_motor_pvt_command(4, 0x03, &cmds[2]);
		}
		sleep(3);
		cnt++;
	}
}



void test_ema_sync2()
{
	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
    robot_candevice.enable_devices_all();
	std::cout << "init ok" << std::endl;
	st_motor_cmd cmd = {0.0, 0.0, 0.0, 0.0, 0.0};
	st_motor_data motor_data;

	while (1)
	{
		// cmd.q_des = 0;
		// cmd.qd_des = 0;
		// cmd.tau_ff = 0;
		// cmd.kp = 0.00;
		// cmd.kd = 0.00;
		robot_candevice.set_motor_pvt_command(3, 0x07, &cmd);
		robot_candevice.set_motor_pvt_command(3, 0x08, &cmd);


		robot_candevice.get_motor_pvt(3, 0x07, &motor_data);
		std::cout << "0x07: " << motor_data.q << " " << motor_data.qd << " " << motor_data.tau << std::endl;


		robot_candevice.get_motor_pvt(3, 0x08, &motor_data);
		std::cout << "0x08: " << motor_data.q << " " << motor_data.qd << " " << motor_data.tau << std::endl;
		sleep(2);
		// motor_data_pvt_all = robot_candevice.get_motor_data_all();
        
		// robot_candevice.set_motor_position(3, 90, 0.0);
        
		// 获取所有电机位置
        // std::vector<float> positions = robot_candevice.get_position_all();
		// std::unordered_map<int, std::unordered_map<int, st_motor_info*>> *motor_info_all = robot_candevice.get_motor_info_all();
		// for (auto &kv : *motor_info_all) 
		// {
		// 	int can_fd = kv.first;
		// 	for (auto &kv2 : kv.second) {
		// 		int motor_id = kv2.first;
		// 		st_motor_info *motor_info = kv2.second;
		// 		printf("can_fd: %d, motor_id: %d, motor_temp: %f, driver_temp: %f, voltage: %f, current: %f, power: %f\n",
		// 			can_fd, motor_id, motor_info->motor_temp, motor_info->drive_temp, motor_info->voltage, motor_info->current, motor_info->power);
		// 	}
		// // 获取电机状态
		// }

    }
}


void test_ema_sync()
{
	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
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


//////////////////////////////////////////  达妙电机测试 //////////////////////////////////////////////////
// 原子标志，用于安全地跨线程修改
std::atomic<bool> running(true);

// Ctrl+C 触发的信号处理函数
void signalHandler(int signum) {
    running = false;
    std::cerr << "\nInterrupt signal (" << signum << ") received.\n";
}


int test_damiao_status_sync()
{
	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
    robot_candevice.enable_devices_all();
	std::cout << "init ok" << std::endl;


	// std::unordered_map<int, std::unordered_map<int, st_motor_info*>> *motor_info_all;
	// motor_info_all = robot_candevice.get_motor_info_all();
	// for (auto &kv : *motor_info_all) {
    //     int can_fd = kv.first;
    //     for (auto &kv2 : kv.second) {
    //         int motor_id = kv2.first;
    //         st_motor_info *motor_info = kv2.second;
    //         printf("can_fd: %d, motor_id: %d, motor_temp: %f, drive_temp: %f, voltage: %f, current: %f, power: %f\n",
    //                can_fd, motor_id, motor_info->motor_temp, motor_info->drive_temp, motor_info->voltage, motor_info->current, motor_info->power);
    //     }
    // }
		
	robot_candevice.disable_devices_all();
}


int test_damiao_pos_sync()
{
	// 极简退出标志，全局仅用于信号处理
	// 设置can0波特率，并对can0 up
  	can_up_and_set_bitrate("can0", 1000000);
	uint16_t canid = 0x01;
	uint16_t mstid = 0x00;
	int can_fd = -1;
	std::signal(SIGINT, signalHandler);

    try
    {
        // 3. 创建硬件接口+500Hz控制闭环【必须保留，达妙核心驱动】
        std::unordered_map<uint16_t, damiao::DmActData> id2dm_data_;
        id2dm_data_.emplace(canid, damiao::DmActData{
            .motorType = damiao::DM4310_48V,
            .mode = damiao::MIT_MODE,
            .can_id=canid,
            .mst_id=mstid,
            .pos = 10,
            .vel = 1,
            .effort = 1,
            .cmd_pos = 0,
            .cmd_vel = 0,
            .cmd_effort = 0 });

        // 4. 电机基础初始化【只执行1次】
        auto& motor_data = id2dm_data_[canid];
        motor_data.motorType = damiao::DM4310_48V;
        motor_data.can_id = canid;
        motor_data.kp = 50.0;  // 刚度系数，测试默认值即可
        motor_data.kd = 5.0;   // 阻尼系数，测试默认值即可

		std::shared_ptr<damiao::Motor_Control> motor_ctl = std::make_shared<damiao::Motor_Control>("can0", &can_fd, &id2dm_data_);
        // 获取电机控制实例，上电+置零+切换控制模式
        motor_ctl->enable_all();  // 电机上电使能（必须）
	
		// 切换控制模式【二选一，注释另一个即可，推荐用POS_VEL】
        motor_ctl->switchControlMode(*motor_ctl->get_motor(canid), damiao::POS_VEL);  // 位置+速度模式(测试首选)
		// ✅ 模式1：位置+速度控制【推荐，当前启用的模式】，修改这两个值即可测试



		// 交互式控制循环
		std::cout << "\n========================================" << std::endl;
		std::cout << "交互式控制模式" << std::endl;
		std::cout << "输入格式: <电机ID> <目标位置(弧度)>" << std::endl;
		std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
		std::cout << "========================================\n" << std::endl;

		std::string input;
		while (running)
		{
			std::cout << "请输入控制指令: ";
			std::getline(std::cin, input);

			// 检查退出命令
			if (input == "q" || input == "quit" || input == "exit")
			{
				std::cout << "退出控制循环" << std::endl;
				break;
			}

			// 解析输入: 电机ID 和 位置
			std::istringstream iss(input);
			int motor_id;
			float position;

			if (iss >> motor_id >> position)
			{
				// 验证电机ID是否有效
			
				std::cout << "can_fd: " << can_fd << " " << "控制电机 ID : " << motor_id
							<< ", 目标位置: " << std::fixed << std::setprecision(3)
							<< position << " 弧度" << std::endl;
				// robot_candevice.set_motor_position(can_fd, motor_id, position);
				motor_data.cmd_pos = position;  // 目标位置：1.57rad ≈ 90度
				motor_data.cmd_vel = 0.8;   // 目标速度：0.3rad/s 低速转动
				motor_ctl->control_pos_vel(*motor_ctl->get_motor(motor_id), motor_data.cmd_pos, motor_data.cmd_vel);
				sleep(3);
				motor_ctl->read();
				
			}
			else
			{
				std::cout << "输入格式错误! 请使用: <电机ID> <目标位置(弧度)>" << std::endl;
				std::cout << "例如: 1 0.5" <<  std::endl;	// 设置can0波特率，并对can0 up

			}			
		}
		// 退出时：电机失能（下电，防止抱死，必做）
		motor_ctl->disable_all();
		std::cout << "\n电机已停止, 程序退出" << std::endl;
	}
    catch (const std::exception& e)
    {
        std::cerr << "电机控制异常: " << e.what() << std::endl;
        return 1;
    }
    return 0;
}




int test_damiao_pos_facri_sync()
{
	// 极简退出标志，全局仅用于信号处理
	// 设置can0波特率，并对can0 up
	std::signal(SIGINT, signalHandler);
  	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
    robot_candevice.enable_devices_all();
	int can_fd = 3;

    try
    {
		// 交互式控制循环
		std::cout << "\n========================================" << std::endl;
		std::cout << "交互式控制模式" << std::endl;
		std::cout << "输入格式: <电机ID> <目标位置(弧度)>" << std::endl;
		std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
		std::cout << "========================================\n" << std::endl;

		std::string input;
		int motor_id;
		float position;
		while (running)
		{
			std::cout << "请输入控制指令: ";
			std::getline(std::cin, input);

			// 检查退出命令
			if (input == "q" || input == "quit" || input == "exit")
			{
				std::cout << "退出控制循环" << std::endl;
				break;
			}

			// 解析输入: 电机ID 和 位置
			std::istringstream iss(input);
			

			if (iss >> motor_id >> position)
			{
				// 验证电机ID是否有效
			
				std::cout << "can_fd: " << can_fd << " " << "控制电机 ID : " << motor_id
							<< ", 目标位置: " << std::fixed << std::setprecision(3)
							<< position << " 弧度" << std::endl;
				// robot_candevice.set_motor_position(can_fd, motor_id, position);
				robot_candevice.set_motor_position(can_fd, motor_id, position);
				sleep(3);
				auto _ = robot_candevice.get_position_all();				
			}
			else
			{
				std::cout << "输入格式错误! 请使用: <电机ID> <目标位置(弧度)>" << std::endl;
				std::cout << "例如: 1 0.5" << std::endl;	// 设置can0波特率，并对can0 up
			}			
		}
		// 退出时：电机失能（下电，防止抱死，必做）
		robot_candevice.disable_devices_all();
		std::cout << "\n电机已停止, 程序退出" << std::endl;
	}
    catch (const std::exception& e)
    {
        std::cerr << "电机控制异常: " << e.what() << std::endl;
        return 1;
    }
    return 0;
}


int test_damiao_pvt_sync()
{
	// 极简退出标志，全局仅用于信号处理
	// 设置can0波特率，并对can0 up
  	can_up_and_set_bitrate("can0", 1000000);
	uint16_t canid = 0x01;
	uint16_t mstid = 0x00;
	int can_fd = -1;
	std::signal(SIGINT, signalHandler);

    try
    {
        // 3. 创建硬件接口+500Hz控制闭环【必须保留，达妙核心驱动】
        std::unordered_map<uint16_t, damiao::DmActData> id2dm_data_;
        id2dm_data_.emplace(canid, damiao::DmActData{
            .motorType = damiao::DM4310_48V,
            .mode = damiao::MIT_MODE,
            .can_id=canid,
            .mst_id=mstid,
            .pos = 10,
            .vel = 1,
            .effort = 1,
            .cmd_pos = 0,
            .cmd_vel = 0,
            .cmd_effort = 0 });

        // 4. 电机基础初始化【只执行1次】
        auto& motor_data = id2dm_data_[canid];
        motor_data.motorType = damiao::DM4310_48V;
        motor_data.can_id = canid;
        motor_data.kp = 50.0;  // 刚度系数，测试默认值即可
        motor_data.kd = 5.0;   // 阻尼系数，测试默认值即可

		std::shared_ptr<damiao::Motor_Control> motor_ctl = std::make_shared<damiao::Motor_Control>("can0", &can_fd, &id2dm_data_);
        // 获取电机控制实例，上电+置零+切换控制模式
		for(int i=0;i<10;i++)
        	motor_ctl->enable_all();  // 电机上电使能（必须）
	
		// 切换控制模式【二选一，注释另一个即可，推荐用POS_VEL】
        motor_ctl->switchControlMode(*motor_ctl->get_motor(canid), damiao::MIT);  // 位置+速度模式(测试首选)

		int cnt = 0;
		while(running)
		{
			motor_ctl->read();
			float q = sin(std::chrono::system_clock::now().time_since_epoch().count() / 1e9);
        
			//2025年12月14日：MIT模式控制命令，这里控制位置的变化，范围为[-8, 8]
			motor_ctl->control_mit(*motor_ctl->get_motor(canid), 10, 0.0001, q*0.1, 0, 0);

			// if (cnt % 2 == 0)
			// {
			// 	motor_ctl->control_mit(*motor_ctl->get_motor(canid), 0.0, 0.3, 0.0, -0.5, 0);
			// }
			// else
			// {
			// 	motor_ctl->control_mit(*motor_ctl->get_motor(canid), 0.0, 0.3, 0.0, 0.5, 0);
			// }
			cnt++;
			sleep(1);
		}

		// motor_ctl->control_mit(*motor_ctl->motors[canid], 50, 0.01, 3.14, 0.0, 0.0);
		// motor_ctl->read();
		motor_ctl->disable_all();
		std::cout << "\n电机已停止, 程序退出" << std::endl;
	}
    catch (const std::exception& e)
    {
        std::cerr << "电机控制异常: " << e.what() << std::endl;
        return 1;
    }
    return 0;
}



// 平滑插值点头动作函数
void perform_nodding_action(RobotCANDevice& robot_candevice, int can_fd, int head_pitch_id,
                            float start_pos, float end_pos, int num_points, int delay_ms)
{
	st_motor_cmd pitch_motor_cmd;

	printf("执行点头动作: 从 %.2f 到 %.2f，共 %d 个插值点\n", start_pos, end_pos, num_points);

	// 生成插值点并执行
	for (int i = 0; i <= num_points; i++)
	{
		// 计算当前插值点的位置（线性插值）
		float t = (float)i / num_points;  // 归一化参数 [0, 1]
		float current_pos = start_pos + t * (end_pos - start_pos);

		// 设置电机参数
		pitch_motor_cmd.kp = 11.0;
		pitch_motor_cmd.kd = 0.5;
		pitch_motor_cmd.q_des = current_pos;
		pitch_motor_cmd.qd_des = 0.0f;
		pitch_motor_cmd.tau_ff = 0.0f;

		// 发送控制命令
		robot_candevice.set_motor_pvt_command(can_fd, head_pitch_id, &pitch_motor_cmd);

		// 打印进度
		// printf("  插值点 %d/%d: 位置 = %.3f\n", i, num_points, current_pos);

		// 延时，让电机有时间到达该位置
		usleep(delay_ms * 1000);
	}

	printf("点头动作完成\n");
}

int test_damiao_node_shake_sync()
{
	// 极简退出标志，全局仅用于信号处理
	// 设置can0波特率，并对can0 up
	std::signal(SIGINT, signalHandler);
  	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
	sleep(2);
    robot_candevice.enable_devices_all();
	int can_fd = 3;
	int head_pitch_id = 0xca;
	int head_yaw_id = 0xc9;
	st_motor_cmd pitch_motor_cmd;
	st_motor_cmd yaw_motor_cmd;
	st_motor_data pitch_motor_data;
	st_motor_data yaw_motor_data;
	/* 获取所有的状态 */
	auto _ = robot_candevice.get_position_all();

	getchar();
	/* 将两个电机置于初始位置，目视前方 */
	pitch_motor_cmd.kp = 11.0;
	pitch_motor_cmd.kd = 0.5;
	pitch_motor_cmd.q_des = 0.0f; /* 初始位置：最高点 */
	pitch_motor_cmd.qd_des = 0.0f;
	pitch_motor_cmd.tau_ff = 0.0f;
	yaw_motor_cmd.kp = 11.0;
	yaw_motor_cmd.kd = 0.5;
	yaw_motor_cmd.q_des = 0.0f;
	yaw_motor_cmd.qd_des = 0.0f;
	yaw_motor_cmd.tau_ff = 0.0f;

	robot_candevice.set_motor_pvt_command(can_fd, head_pitch_id, &pitch_motor_cmd);
	robot_candevice.set_motor_pvt_command(can_fd, head_yaw_id, &yaw_motor_cmd);
	printf("\n头部电机已初始化到起始位置 (最高点: 0.0)\n");
	printf("准备执行点头动作...\n");

	getchar();
	
    try
    {
		// 交互式控制循环
		std::cout << "\n========================================" << std::endl;
		std::cout << "交互式控制模式" << std::endl;
		std::cout << "输入格式: 1 点头, 2 摇头" << std::endl;
		std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
		std::cout << "========================================\n" << std::endl;

		std::string input;
		int input_cmd = 0;
		while (running)
		{
			std::cout << "请输入控制指令: 1 点头, 2 摇头, q or quit or exit 退出:" << std::endl;
			std::getline(std::cin, input);

			// 检查退出命令
			if (input == "q" || input == "quit" || input == "exit")
			{
				std::cout << "退出控制循环" << std::endl;
				break;
			}
		

			// 解析输入: 电机ID 和 位置
			std::istringstream iss(input);
			if (!(iss >> input_cmd))
			{
				std::cout << "输入格式错误! 请输入整数控制指令" << std::endl;
				continue;
			}
			else
			{
				if (input_cmd == 1)
				{
					// 执行点头动作：从最高点(0)平滑插值到最低点(-1.37)，使用20个插值点，每点延时100ms
					perform_nodding_action(robot_candevice, can_fd, head_pitch_id,
												0.0f, -1.37f, 20, 50);

					// 点头完成后，返回最高点
					// sleep(1);
					printf("\n准备返回起始位置...\n");
					perform_nodding_action(robot_candevice, can_fd, head_pitch_id,
												-1.37f, 0.0f, 20, 50);
				}
				else if (input_cmd == 2)
				{
					// 执行点头动作：从最高点(0)平滑插值到最低点(-1.37)，使用20个插值点，每点延时100ms
					perform_nodding_action(robot_candevice, can_fd, head_yaw_id,
												0.0f, -1.4f, 20, 50);

					// 点头完成后，返回最高点
					perform_nodding_action(robot_candevice, can_fd, head_yaw_id,
												-1.4, 1.6f, 40, 50);

					perform_nodding_action(robot_candevice, can_fd, head_yaw_id,
												1.6, 0.0, 20, 50);
				}
				else
				{
					std::cout << "输入格式错误! 请输入整数控制指令" << std::endl;
					continue;
				}
			}
		}
	}
    catch (const std::exception& e)
    {
        std::cerr << "电机控制异常: " << e.what() << std::endl;
        return 1;
    }
    return 0;
}



// void test_eha_kinematic_hip_pitch_decouple()
// {
// 	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

// 	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
//     RobotCANDevice robot_candevice(config_file);
//     robot_candevice.enable_devices_all();
// 	std::cout << "init ok" << std::endl;
// 	std::string input;
// 	float angle;

// 	st_motor_cmd zero_tau = {0.0, 0.0, 0.0, 0.0, 0.0};

// 	st_motor_cmd cmd = {0.0, 0.0, 0.0, 0.0, 0.0};

// 	motor_data_pvt_all = robot_candevice.get_motor_data_all();
// 	robot_candevice.set_motor_pvt_command(3, 1, &zero_tau);
// 	getchar();
// 	/* 设置为0 */
// 	// 交互式控制循环
//     std::cout << "\n========================================" << std::endl;
//     std::cout << "交互式控制模式" << std::endl;
//     std::cout << "输入格式: <can fd> <电机ID> <angle>" << std::endl;
//     std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
//     std::cout << "========================================\n" << std::endl;
// 	while (1)
// 	{
// 		std::cout << "请输入控制指令: ";
//         std::getline(std::cin, input);
// 		std::istringstream iss(input);
//         int can_fd, motor_id;
//         // 检查退出命令
//         if (input == "q" || input == "quit" || input == "exit")
//         {
//             std::cout << "退出控制循环" << std::endl;
//             break;
//         }
		
// 		if (iss >> can_fd >> motor_id >> angle)
//         {
//             // 验证电机ID是否有效
// 			std::cout << "can_fd: " << can_fd << " " << "控制电机 ID : " << motor_id
// 						<< ", angle: " << std::fixed << std::setprecision(5) << angle << std::endl;
// 			std::cout << "enter to confirm" << std::endl;
// 			getchar();

// 			cmd.q_des = (calc_hip_LCF_from_theta(angle) - 264.2) / 1000.0;
// 			std::cout << "converted q_des: " << std::fixed << std::setprecision(5) << cmd.q_des << std::endl;
// 			cmd.qd_des = 0.0;
// 			cmd.tau_ff = 0.0;
// 			cmd.kp = 3000.0;
// 			cmd.kd = 0.0;
// 			for(int i = 0; i < 10; i++)
// 			{
// 				robot_candevice.set_motor_pvt_command(can_fd, motor_id, &cmd);
// 				usleep(10000);
// 			}
			
// 		}
// 		sleep(3);
//         st_motor_data motor_data;
// 		robot_candevice.get_motor_pvt(can_fd, motor_id, &motor_data);
// 		std::cout << "can_fd: " << can_fd << " " << "电机 ID : " << motor_id
// 					<< ", pos: " << std::fixed << std::setprecision(5) << motor_data.q
// 					<< ", qd: " << std::fixed << std::setprecision(5) << motor_data.qd
// 					<< ", tau: " << std::fixed << std::setprecision(5) << motor_data.tau << std::endl;
// 		// robot_candevice.set_motor_pvt_command(3, 2, &zero_tau);
// 	}
// 	robot_candevice.disable_devices_all();
// 	robot_candevice.close_devices();
	
// }



// void test_eha_kinematic_knee_decouple()
// {
// 	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

// 	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
//     RobotCANDevice robot_candevice(config_file);
//     robot_candevice.enable_devices_all();
// 	std::cout << "init ok" << std::endl;
// 	std::string input;
// 	float angle;

// 	st_motor_cmd zero_tau = {0.0, 0.0, 0.0, 0.0, 0.0};

// 	st_motor_cmd cmd = {0.0, 0.0, 0.0, 0.0, 0.0};

// 	motor_data_pvt_all = robot_candevice.get_motor_data_all();
// 	robot_candevice.set_motor_pvt_command(3, 1, &zero_tau);
// 	getchar();
// 	/* 设置为0 */
// 	// 交互式控制循环
//     std::cout << "\n========================================" << std::endl;
//     std::cout << "交互式控制模式" << std::endl;
//     std::cout << "输入格式: <can fd> <电机ID> <angle>" << std::endl;
//     std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
//     std::cout << "========================================\n" << std::endl;
// 	while (1)
// 	{
// 		std::cout << "请输入控制指令: ";
//         std::getline(std::cin, input);
// 		std::istringstream iss(input);
//         int can_fd, motor_id;
//         // 检查退出命令
//         if (input == "q" || input == "quit" || input == "exit")
//         {
//             std::cout << "退出控制循环" << std::endl;
//             break;
//         }
		
// 		if (iss >> can_fd >> motor_id >> angle)
//         {
//             // 验证电机ID是否有效
// 			std::cout << "can_fd: " << can_fd << " " << "控制电机 ID : " << motor_id
// 						<< ", angle: " << std::fixed << std::setprecision(5) << angle << std::endl;
// 			std::cout << "enter to confirm" << std::endl;
// 			getchar();

// 			cmd.q_des = (calc_knee_LCF_from_theta(angle) - 264.2) / 1000.0;
// 			std::cout << "converted q_des: " << std::fixed << std::setprecision(5) << cmd.q_des << std::endl;
// 			cmd.qd_des = 0.0;
// 			cmd.tau_ff = 0.0;
// 			cmd.kp = 3000.0;
// 			cmd.kd = 0.0;
// 			for(int i = 0; i < 10; i++)
// 			{
// 				robot_candevice.set_motor_pvt_command(can_fd, motor_id, &cmd);
// 				usleep(10000);
// 			}
			
// 		}
// 		sleep(3);
//         st_motor_data motor_data;
// 		robot_candevice.get_motor_pvt(can_fd, motor_id, &motor_data);
// 		std::cout << "can_fd: " << can_fd << " " << "电机 ID : " << motor_id
// 					<< ", pos: " << std::fixed << std::setprecision(5) << motor_data.q
// 					<< ", qd: " << std::fixed << std::setprecision(5) << motor_data.qd
// 					<< ", tau: " << std::fixed << std::setprecision(5) << motor_data.tau << std::endl;
// 		// robot_candevice.set_motor_pvt_command(3, 2, &zero_tau);
// 	}
// 	robot_candevice.disable_devices_all();
// 	robot_candevice.close_devices();

// }

// void test_eha_kinematic_knee_decouple_csv()
// {
// 	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

// 	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
// 	RobotCANDevice robot_candevice(config_file);
// 	robot_candevice.enable_devices_all();
// 	std::cout << "init ok" << std::endl;

// 	std::string input_csv = "/home/yzt/humanoid/CAN/FACRI/src/input_angles_knee.csv";
// 	std::string output_csv = "/home/yzt/humanoid/CAN/FACRI/src/output_feedback_knee.csv";
// 	int can_fd = 3;
// 	int motor_id = 1;

// 	st_motor_cmd zero_tau = {0.0, 0.0, 0.0, 0.0, 0.0};
// 	st_motor_cmd cmd = {0.0, 0.0, 0.0, 0.0, 0.0};

// 	motor_data_pvt_all = robot_candevice.get_motor_data_all();
// 	robot_candevice.set_motor_pvt_command(can_fd, motor_id, &zero_tau);
// 	std::cout << "Press Enter to start CSV test..." << std::endl;
// 	getchar();

// 	// Read angles and actual positions from CSV
// 	struct AngleData {
// 		float angle;
// 		float actual_position;
// 	};
// 	std::vector<AngleData> angle_data_list;
// 	std::ifstream infile(input_csv);
// 	if (!infile.is_open()) {
// 		std::cerr << "Failed to open input CSV: " << input_csv << std::endl;
// 		robot_candevice.disable_devices_all();
// 		robot_candevice.close_devices();
// 		return;
// 	}

// 	std::string line;
// 	while (std::getline(infile, line)) {
// 		// 跳过空行和注释行
// 		if (line.empty() || line[0] == '#') continue;
// 		// 去除Windows换行符 \r
// 		if (!line.empty() && line.back() == '\r') line.pop_back();

// 		// 将逗号替换为空格，统一分隔符
// 		std::string processed_line = line;
// 		std::replace(processed_line.begin(), processed_line.end(), ',', ' ');

// 		std::istringstream iss(processed_line);
// 		float angle, actual_pos;
// 		if (iss >> angle >> actual_pos) {
// 			// 成功读取两列
// 			angle_data_list.push_back({angle, actual_pos});
// 			std::cout << "angle: " << angle << " actual_pos: " << actual_pos << std::endl;
// 		} else if (iss >> angle) {
// 			// 只有一列
// 			angle_data_list.push_back({angle, 0.0f});
// 			std::cout << "angle: " << angle << " actual_pos: 0" << std::endl;
// 		}
// 	}
// 	infile.close();
// 	std::cout << "Loaded " << angle_data_list.size() << " data entries from CSV" << std::endl;

// 	// Open output CSV
// 	std::ofstream outfile(output_csv);
// 	if (!outfile.is_open()) {
// 		std::cerr << "Failed to open output CSV: " << output_csv << std::endl;
// 		robot_candevice.disable_devices_all();
// 		robot_candevice.close_devices();
// 		return;
// 	}
// 	// Write header
// 	outfile << "target_angle,actual_position,q" << std::endl;

// 	std::cout << "\n========================================" << std::endl;
// 	std::cout << "CSV控制模式" << std::endl;
// 	std::cout << "输入文件: " << input_csv << std::endl;
// 	std::cout << "输出文件: " << output_csv << std::endl;
// 	std::cout << "========================================\n" << std::endl;

// 	// Process each angle
// 	for (size_t i = 0; i < angle_data_list.size(); i++) {
// 		float angle = angle_data_list[i].angle;
// 		float actual_pos = angle_data_list[i].actual_position;
// 		std::cout << "[" << (i+1) << "/" << angle_data_list.size() << "] ";
// 		std::cout << "角度: " << std::fixed << std::setprecision(5) << angle;
// 		std::cout << ", 真实位置: " << actual_pos;

// 		cmd.q_des = calc_knee_LCF_from_theta(angle) / 1000.0;
// 		cmd.qd_des = 0.0;
// 		cmd.tau_ff = 0.0;
// 		cmd.kp = 3000.0;
// 		cmd.kd = 0.0;

// 		std::cout << " -> q_des: " << std::fixed << std::setprecision(5) << cmd.q_des << std::endl;

// 		// Send command multiple times
// 		for(int j = 0; j < 10; j++) {
// 			robot_candevice.set_motor_pvt_command(can_fd, motor_id, &cmd);
// 			usleep(10000);
// 		}

// 		// Wait and get feedback
// 		sleep(3);
// 		st_motor_data motor_data;
// 		robot_candevice.get_motor_pvt(can_fd, motor_id, &motor_data);

// 		std::cout << "反馈: pos=" << std::fixed << std::setprecision(5) << motor_data.q
// 				<< ", qd=" << motor_data.qd
// 				<< ", tau=" << motor_data.tau << std::endl;

// 		// Save to CSV
// 		outfile << std::fixed << std::setprecision(5);
// 		outfile << angle << ","
// 				<< actual_pos << ","
// 				<< motor_data.q << std::endl;
// 	}

// 	outfile.close();
// 	std::cout << "\n测试完成,数据已保存到: " << output_csv << std::endl;

// 	robot_candevice.disable_devices_all();
// 	robot_candevice.close_devices();
// }

// void test_eha_kinematic_hip_pitch_decouple_reverse()
// {
// 	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

// 	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
//     RobotCANDevice robot_candevice(config_file);
//     robot_candevice.enable_devices_all();
// 	std::cout << "init ok" << std::endl;
// 	std::string input;
// 	float length_mm;

// 	st_motor_cmd zero_tau = {0.0, 0.0, 0.0, 0.0, 0.0};

// 	st_motor_cmd cmd = {0.0, 0.0, 0.0, 0.0, 0.0};

// 	motor_data_pvt_all = robot_candevice.get_motor_data_all();
// 	robot_candevice.set_motor_pvt_command(3, 2, &zero_tau);
// 	getchar();
// 	/* 设置为0 */
// 	// 交互式控制循环
//     std::cout << "\n========================================" << std::endl;
//     std::cout << "交互式控制模式" << std::endl;
//     std::cout << "输入格式: <can fd> <电机ID> <length mm>" << std::endl;
//     std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
//     std::cout << "========================================\n" << std::endl;
// 	while (1)
// 	{
// 		std::cout << "请输入控制指令: ";
//         std::getline(std::cin, input);
// 		std::istringstream iss(input);
//         int can_fd, motor_id;
//         // 检查退出命令
//         if (input == "q" || input == "quit" || input == "exit")
//         {
//             std::cout << "退出控制循环" << std::endl;
//             break;
//         }
		
// 		if (iss >> can_fd >> motor_id >> length_mm)
//         {
//             // 验证电机ID是否有效
// 			std::cout << "can_fd: " << can_fd << " " << "控制电机 ID : " << motor_id
// 						<< ", length mm: " << std::fixed << std::setprecision(5) << length_mm << std::endl;
// 			std::cout << "enter to confirm" << std::endl;
// 			getchar();

// 			cmd.q_des = (length_mm) / 1000.0;
// 			std::cout << "converted q_des: " << std::fixed << std::setprecision(5) << cmd.q_des << std::endl;
// 			cmd.qd_des = 0.0;
// 			cmd.tau_ff = 0.0;
// 			cmd.kp = 3000.0;
// 			cmd.kd = 0.0;

			
// 			for(int i = 0; i < 10; i++)
// 			{
// 				robot_candevice.set_motor_pvt_command(can_fd, motor_id, &cmd);
// 				usleep(10000);
// 			}

// 			float theta = calc_hip_theta_from_LCF(length_mm + 264.2);
// 			std::cout << "converted theta: " << std::fixed << std::setprecision(5) << theta << std::endl;
			
// 		}
// 		sleep(3);
//         st_motor_data motor_data;
// 		robot_candevice.get_motor_pvt(can_fd, motor_id, &motor_data);
// 		std::cout << "can_fd: " << can_fd << " " << "电机 ID : " << motor_id
// 					<< ", pos: " << std::fixed << std::setprecision(5) << motor_data.q
// 					<< ", qd: " << std::fixed << std::setprecision(5) << motor_data.qd
// 					<< ", tau: " << std::fixed << std::setprecision(5) << motor_data.tau << std::endl;
// 		// robot_candevice.set_motor_pvt_command(3, 2, &zero_tau);
// 	}
// 	robot_candevice.disable_devices_all();
// 	robot_candevice.close_devices();

// }

// void test_eha_kinematic_hip_pitch_decouple_csv()
// {
// 	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

// 	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
// 	RobotCANDevice robot_candevice(config_file);
// 	robot_candevice.enable_devices_all();
// 	std::cout << "init ok" << std::endl;

// 	std::string input_csv = "/home/yzt/humanoid/CAN/FACRI/src/input_angles_hip.csv";
// 	std::string output_csv = "/home/yzt/humanoid/CAN/FACRI/src/output_feedback_hip.csv";
// 	int can_fd = 3;
// 	int motor_id = 2;

// 	st_motor_cmd zero_tau = {0.0, 0.0, 0.0, 0.0, 0.0};
// 	st_motor_cmd cmd = {0.0, 0.0, 0.0, 0.0, 0.0};

// 	motor_data_pvt_all = robot_candevice.get_motor_data_all();
// 	robot_candevice.set_motor_pvt_command(can_fd, motor_id, &zero_tau);
// 	std::cout << "Press Enter to start CSV test..." << std::endl;
// 	getchar();

// 	// Read angles and actual positions from CSV
// 	struct AngleData {
// 		float angle;
// 		float actual_position;
// 	};
// 	std::vector<AngleData> angle_data_list;
// 	std::ifstream infile(input_csv);
// 	if (!infile.is_open()) {
// 		std::cerr << "Failed to open input CSV: " << input_csv << std::endl;
// 		robot_candevice.disable_devices_all();
// 		robot_candevice.close_devices();
// 		return;
// 	}

// 	std::string line;
// 	while (std::getline(infile, line)) {
// 		// 跳过空行和注释行
// 		if (line.empty() || line[0] == '#') continue;
// 		// 去除Windows换行符 \r
// 		if (!line.empty() && line.back() == '\r') line.pop_back();

// 		// 将逗号替换为空格，统一分隔符
// 		std::string processed_line = line;
// 		std::replace(processed_line.begin(), processed_line.end(), ',', ' ');

// 		std::istringstream iss(processed_line);
// 		float angle, actual_pos;
// 		if (iss >> angle >> actual_pos) {
// 			// 成功读取两列
// 			angle_data_list.push_back({angle, actual_pos});
// 			std::cout << "angle: " << angle << " actual_pos: " << actual_pos << std::endl;
// 		} else if (iss >> angle) {
// 			// 只有一列
// 			angle_data_list.push_back({angle, 0.0f});
// 			std::cout << "angle: " << angle << " actual_pos: 0" << std::endl;
// 		}
// 	}
// 	infile.close();
// 	std::cout << "Loaded " << angle_data_list.size() << " data entries from CSV" << std::endl;

// 	// Open output CSV
// 	std::ofstream outfile(output_csv);
// 	if (!outfile.is_open()) {
// 		std::cerr << "Failed to open output CSV: " << output_csv << std::endl;
// 		robot_candevice.disable_devices_all();
// 		robot_candevice.close_devices();
// 		return;
// 	}
// 	// Write header
// 	outfile << "target_angle,actual_position,q" << std::endl;

// 	std::cout << "\n========================================" << std::endl;
// 	std::cout << "CSV控制模式" << std::endl;
// 	std::cout << "输入文件: " << input_csv << std::endl;
// 	std::cout << "输出文件: " << output_csv << std::endl;
// 	std::cout << "========================================\n" << std::endl;

// 	// Process each angle
// 	for (size_t i = 0; i < angle_data_list.size(); i++) {
// 		float angle = angle_data_list[i].angle;
// 		float actual_pos = angle_data_list[i].actual_position;
// 		std::cout << "[" << (i+1) << "/" << angle_data_list.size() << "] ";
// 		std::cout << "角度: " << std::fixed << std::setprecision(5) << angle;
// 		std::cout << ", 真实位置: " << actual_pos;

// 		cmd.q_des = calc_hip_LCF_from_theta(angle) / 1000.0;
// 		cmd.qd_des = 0.0;
// 		cmd.tau_ff = 0.0;
// 		cmd.kp = 3000.0;
// 		cmd.kd = 0.0;

// 		std::cout << " -> q_des: " << std::fixed << std::setprecision(5) << cmd.q_des << std::endl;

// 		// Send command multiple times
// 		for(int j = 0; j < 10; j++) {
// 			robot_candevice.set_motor_pvt_command(can_fd, motor_id, &cmd);
// 			usleep(10000);
// 		}

// 		// Wait and get feedback
// 		sleep(3);
// 		st_motor_data motor_data;
// 		robot_candevice.get_motor_pvt(can_fd, motor_id, &motor_data);

// 		std::cout << "反馈: pos=" << std::fixed << std::setprecision(5) << motor_data.q
// 				<< ", qd=" << motor_data.qd
// 				<< ", tau=" << motor_data.tau << std::endl;

// 		// Save to CSV
// 		outfile << std::fixed << std::setprecision(5);
// 		outfile << angle << ","
// 				<< actual_pos << ","
// 				<< motor_data.q << std::endl;
// 	}

// 	outfile.close();
// 	std::cout << "\n测试完成,数据已保存到: " << output_csv << std::endl;

// 	robot_candevice.disable_devices_all();
// 	robot_candevice.close_devices();
// }



void test_seenpin_sync()
{
	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
    robot_candevice.enable_devices_all();
	std::cout << "init ok" << std::endl;

	st_motor_cmd zero_tau = {0.0, 0.0, 0.0, 0.0, 0.0}, cmd = {0.0, 0.0, 0.0, 0.0, 0.0};
	st_motor_data motor_data;
	// robot_candevice.set_motor_pvt_command("can0", 0x0e, &zero_tau);
	// motor_data_pvt_all = robot_candevice.get_motor_data_all();
	// for (auto &kv : *motor_data_pvt_all) {
    //     int can_fd = kv.first;
    //     for (auto &kv2 : kv.second) {
    //         int motor_id = kv2.first;
    //         st_motor_data *motor_data = kv2.second;
    //         printf("can_fd: %d, motor_id: %d, pos: %f, qd: %f, tau: %f\n",
    //                can_fd, motor_id, motor_data->q, motor_data->qd, motor_data->tau);
    //     }
    // }


	// 交互式控制循环
    std::cout << "\n========================================" << std::endl;
    std::cout << "交互式控制模式" << std::endl;
    std::cout << "输入格式: <CAN FD> <电机ID> <kp> <kd> <q> <dq> <force>" << std::endl;
    std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
    std::cout << "========================================\n" << std::endl;

    std::string input;
    while (true)
    {
        std::cout << "请输入控制指令: ";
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
        float kp, kd, q, dq, force;
		
		
        if (iss >> can_fd >> motor_id >> kp >> kd >> q >> dq >> force)
        {
            // 验证电机ID是否有效
           
			std::cout << "can_fd: " << can_fd << " " << "控制电机 ID : " << motor_id
			<< " kp: " << kp << " kd: " << kd << " q: " << q << " dq: " << dq << " force: " << force << std::endl;
						
			cmd.kp = kp;
			cmd.kd = kd;
			cmd.q_des = q;
			cmd.qd_des = dq;
			cmd.tau_ff = force;
			robot_candevice.set_motor_pvt_command(can_fd, motor_id, &cmd);
			
			robot_candevice.get_motor_pvt(can_fd, motor_id, &motor_data);
			printf("can_fd: %d, motor_id: %d, pos: %f, qd: %f, tau: %f\n",
                   can_fd, motor_id, motor_data.q, motor_data.qd, motor_data.tau);
        }
        else
        {
            std::cout << "输入格式错误! 请使用: <CAN FD> <电机ID> <kp> <kd> <q> <dq> <force>" << std::endl;
            std::cout << "例如: 3 0x01 3000.0 0.0 0.0 0.0 0.0" << std::endl;
        }
		// 获取所有电机位置
        std::vector<float> positions = robot_candevice.get_position_all();
    }
	robot_candevice.disable_devices_all();
}




void test_ankle_parrel_series_sync()
{
	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
    robot_candevice.enable_devices_all();
	std::cout << "init ok" << std::endl;

	st_motor_cmd zero_tau = {0.0, 0.0, 0.0, 0.0, 0.0}, cmd_3 = {0.0, 0.0, 0.0, 0.0, 0.0}, cmd_4 = {0.0, 0.0, 0.0, 0.0, 0.0};
	st_motor_data motor_data;
	robot_candevice.set_motor_pvt_command(3, 0x03, &zero_tau);
	robot_candevice.set_motor_pvt_command(3, 0x04, &zero_tau);
	// std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;
	// motor_data_pvt_all = robot_candevice.get_motor_data_all();
	// for (auto &kv : *motor_data_pvt_all) {
    //     int can_fd = kv.first;
    //     for (auto &kv2 : kv.second) {
    //         int motor_id = kv2.first;
    //         st_motor_data *motor_data = kv2.second;
    //         printf("can_fd: %d, motor_id: %d, pos: %f, qd: %f, tau: %f\n",
    //                can_fd, motor_id, motor_data->q, motor_data->qd, motor_data->tau);
    //     }
    // }

	Ankle ankle;
	// ===== 测试输入 =====
	Eigen::Vector4d q = Eigen::VectorXd::Zero(4);
	Eigen::Vector4d vel = Eigen::VectorXd::Zero(4);
	Eigen::Vector4d tau = Eigen::VectorXd::Zero(4);
	std::cout << "==== Before Decouple ====" << std::endl;
	std::cout << "q: " << q.transpose() << std::endl;
	std::cout << "vel: " << vel.transpose() << std::endl;
	std::cout << "tau: " << tau.transpose() << std::endl;


	// 交互式控制循环
    std::cout << "\n========================================" << std::endl;
    std::cout << "交互式控制模式" << std::endl;
    std::cout << "输入格式: <pitch_q> <roll_q>" << std::endl;
    std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
    std::cout << "========================================\n" << std::endl;

    std::string input;
    while (true)
    {
        std::cout << "请输入控制指令: ";
        std::getline(std::cin, input);

        // 检查退出命令
        if (input == "q" || input == "quit" || input == "exit")
        {
            std::cout << "退出控制循环" << std::endl;
            break;
        }

        // 解析输入: 电机ID 和 位置
        std::istringstream iss(input);
        int can_fd = 3, motor3_id = 0x03, motor4_id = 0x04;
        float pitch_q, roll_q;
		float kp3 = 0.01, kd3 = 0.001, kp4 = 0.01, kd4 = 0.001;
		float q3_off_set = -0.1115, q4_off_set = -0.5698;
		// right_q7_off_set = -0.4188, right_q8_off_set = -0.2618; 右腿的ema offset


        if (iss >> pitch_q >> roll_q)
        {
            // 验证电机ID是否有效
           
			std::cout << " pitch_q: " << pitch_q << " roll_q: " << roll_q << std::endl;
			/* 左腿 */		
			q[0] = pitch_q;
			q[1] = roll_q;
			vel[0] = 0.0;
			vel[1] = 0.0;
			tau[0] = 0.0;
			tau[1] = 0.0;



			q[2] = pitch_q;   // pitch  -0.6981
			q[3] = roll_q;  // roll
			vel[2] = 0.0;//fuyang
			vel[3] = 0.0;//cebai

			tau[2] = 0.0;
			tau[3] = 0.0;

			// ===== 并联 → 串联 =====
			ankle.getDecoupleQVT(q, vel, tau);

			std::cout << "after convert q: " << q.transpose() << std::endl;
			cmd_3.kp = kp3;
			cmd_3.kd = kd3;
			cmd_3.q_des = -q[0] + q3_off_set;
			cmd_3.qd_des = vel[0];
			cmd_3.tau_ff = tau[0];
			

			cmd_4.kp = kp4;
			cmd_4.kd = kd4;
			cmd_4.q_des = -q[1] + q4_off_set;
			cmd_4.qd_des = vel[1];
			cmd_4.tau_ff = tau[1];

			std::cout << "3 q_des: " << cmd_3.q_des;
			std::cout << "4 q_des: " << cmd_4.q_des;
			robot_candevice.set_motor_pvt_command(can_fd, motor3_id, &cmd_3);
			robot_candevice.set_motor_pvt_command(can_fd, motor4_id, &cmd_4);
			
			sleep(3);
			robot_candevice.get_motor_pvt(can_fd, motor3_id, &motor_data);
			printf("can_fd: %d, motor3_id: %d, pos: %f, qd: %f, tau: %f\n",
                   can_fd, motor3_id, motor_data.q, motor_data.qd, motor_data.tau);
				   
			robot_candevice.get_motor_pvt(can_fd, motor4_id, &motor_data);
			printf("can_fd: %d, motor4_id: %d, pos: %f, qd: %f, tau: %f\n",
                   can_fd, motor4_id, motor_data.q, motor_data.qd, motor_data.tau);
        }
        else
        {
            std::cout << "输入格式错误! 请使用: <pitch_q> <roll_q>" << std::endl;
            std::cout << "例如: -0.05022 0.03696" << std::endl;
        }
		// 获取所有电机位置
        std::vector<float> positions = robot_candevice.get_position_all();
    }
	robot_candevice.disable_devices_all();
}



void test_hip_pitch_parrel_serries_sync()
{
	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
    robot_candevice.enable_devices_all();
	std::cout << "init ok" << std::endl;

	st_motor_cmd zero_tau = {0.0, 0.0, 0.0, 0.0, 0.0}, cmd = {0.0, 0.0, 0.0, 0.0, 0.0};
	st_motor_data motor_data;
	robot_candevice.set_motor_pvt_command(3, 0x0b, &zero_tau);
	Hip hip;
	// ===== 测试输入 =====
	
	// 交互式控制循环
    std::cout << "\n========================================" << std::endl;
    std::cout << "交互式控制模式" << std::endl;
    std::cout << "输入格式: <hip_q rad>" << std::endl;
    std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
    std::cout << "========================================\n" << std::endl;

    std::string input;
	float kp = 50000, kd = 0;
    double hip_q, hip_vel, hip_tau;
    while (true)
    {
        std::cout << "请输入控制指令: ";
        std::getline(std::cin, input);

        // 检查退出命令
        if (input == "q" || input == "quit" || input == "exit")
        {
            std::cout << "退出控制循环" << std::endl;
            break;
        }

        // 解析输入: 电机ID 和 位置
        std::istringstream iss(input);
        int can_fd = 3, motor3_id = 0x0b;

        if (iss >> hip_q >> hip_vel >> hip_tau)
        {
            // 验证电机ID是否有效
           
			std::cout << " hip_q: " << hip_q << " hip_vel: " << hip_vel << " hip_tau: " << hip_tau << std::endl;
					
			// ===== 并联 → 串联 =====
			hip.getDecoupleQVT(hip_q, hip_vel, hip_tau);

			std::cout << "after convert q: " << hip_q << " vel: " << hip_vel << " tau: " << hip_tau << std::endl;
			cmd.kp = kp;
			cmd.kd = kd;
			cmd.q_des = hip_q;
			cmd.qd_des = hip_vel;
			cmd.tau_ff = hip_tau;
			std::cout << "q_des: " << cmd.q_des << std::endl;
			getchar();
			
			robot_candevice.set_motor_pvt_command(can_fd, motor3_id, &cmd);

			
			sleep(2);
			robot_candevice.get_motor_pvt(can_fd, motor3_id, &motor_data);
			printf("read device can_fd: %d, motor3_id: %d, pos: %f, qd: %f, tau: %f\n",
                   can_fd, motor3_id, motor_data.q, motor_data.qd, motor_data.tau);
			double reverse_q = motor_data.q;
			double reverse_vel = motor_data.qd;
			double reverse_tau = motor_data.tau;
			hip.getForwardQVT(reverse_q, reverse_vel, reverse_tau);
			std::cout << "after convert q: " << reverse_q << " vel: " << reverse_vel << " tau: " << reverse_tau << std::endl;

		
        }
        else
        {
            std::cout << "输入格式错误! 请使用: <pitch_q> <roll_q>" << std::endl;
            std::cout << "例如: -0.05022 0.03696" << std::endl;
        }
		// 获取所有电机位置
        std::vector<float> positions = robot_candevice.get_position_all();
    }
	robot_candevice.disable_devices_all();
}




void test_knee_pitch_parrel_serries_sync()
{
	std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
    robot_candevice.enable_devices_all();
	std::cout << "init ok" << std::endl;

	st_motor_cmd zero_tau = {0.0, 0.0, 0.0, 0.0, 0.0}, cmd = {0.0, 0.0, 0.0, 0.0, 0.0};
	st_motor_data motor_data;
	robot_candevice.set_motor_pvt_command(3, 0x0b, &zero_tau);
	Knee knee;
	// ===== 测试输入 =====
	
	// 交互式控制循环
    std::cout << "\n========================================" << std::endl;
    std::cout << "交互式控制模式" << std::endl;
    std::cout << "输入格式: <hip_q rad>" << std::endl;
    std::cout << "输入 'q' 或 'quit' 退出" << std::endl;
    std::cout << "========================================\n" << std::endl;

    std::string input;
	float kp = 50000, kd = 0;
    double hip_q, hip_vel, hip_tau;
    while (true)
    {
        std::cout << "请输入控制指令: ";
        std::getline(std::cin, input);

        // 检查退出命令
        if (input == "q" || input == "quit" || input == "exit")
        {
            std::cout << "退出控制循环" << std::endl;
            break;
        }

        // 解析输入: 电机ID 和 位置
        std::istringstream iss(input);
        int can_fd = 3, motor3_id = 0x0b;

        if (iss >> hip_q >> hip_vel >> hip_tau)
        {
            // 验证电机ID是否有效
           
			std::cout << " hip_q: " << hip_q << " hip_vel: " << hip_vel << " hip_tau: " << hip_tau << std::endl;
					
			// ===== 并联 → 串联 =====
			knee.getDecoupleQVT(hip_q, hip_vel, hip_tau);

			std::cout << "after convert q: " << hip_q << " vel: " << hip_vel << " tau: " << hip_tau << std::endl;
			cmd.kp = kp;
			cmd.kd = kd;
			cmd.q_des = hip_q;
			cmd.qd_des = hip_vel;
			cmd.tau_ff = hip_tau;
			std::cout << "q_des: " << cmd.q_des << std::endl;
			getchar();
			
			robot_candevice.set_motor_pvt_command(can_fd, motor3_id, &cmd);

			
			sleep(2);
			robot_candevice.get_motor_pvt(can_fd, motor3_id, &motor_data);
			printf("read device can_fd: %d, motor3_id: %d, pos: %f, qd: %f, tau: %f\n",
                   can_fd, motor3_id, motor_data.q, motor_data.qd, motor_data.tau);
			double reverse_q = motor_data.q;
			double reverse_vel = motor_data.qd;
			double reverse_tau = motor_data.tau;
			knee.getForwardQVT(reverse_q, reverse_vel, reverse_tau);
			std::cout << "after convert q: " << reverse_q << " vel: " << reverse_vel << " tau: " << reverse_tau << std::endl;

		
        }
        else
        {
            std::cout << "输入格式错误! 请使用: <pitch_q> <roll_q>" << std::endl;
            std::cout << "例如: -0.05022 0.03696" << std::endl;
        }
		// 获取所有电机位置
        std::vector<float> positions = robot_candevice.get_position_all();
    }
	robot_candevice.disable_devices_all();
}


void test_semotor_pvt_sync()
{
	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

	std::string config_file = "/home/facri/Desktop/FACRI_SDK/test.yaml";
    RobotCANDevice robot_candevice(config_file);
    // robot_candevice.enable_devices_all();
	std::cout << "init ok" << std::endl;
	std::string input;
	st_motor_cmd cmd;
	st_motor_data mt_data;

	getchar();
	/* 设置为0 */
	// 交互式控制循环
    std::cout << "\n========================================" << std::endl;
    std::cout << "交互式控制模式" << std::endl;
    std::cout << "输入格式: <can name> <电机ID> <kp> <kd> <q> <dq> <tau>" << std::endl;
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
		
		if (iss >> can_name >> motor_id >> cmd.kp >> cmd.kd >> cmd.q_des >> cmd.qd_des >> cmd.tau_ff)
        {
            // 验证电机ID是否有效
           
			std::cout   << "控制电机 ID : " << motor_id
						<< ", kp: " << std::fixed << std::setprecision(3)
						<< cmd.kp << " " << "kd: " << std::fixed << std::setprecision(3)
						<< cmd.kd << " " << "q_des: " << std::fixed << std::setprecision(3)
						<< cmd.q_des << " " << "qd_des: " << std::fixed << std::setprecision(3)
						<< cmd.qd_des << " " << "tau_ff: " << std::fixed << std::setprecision(3)
						<< cmd.tau_ff << std::endl;
			std::cout << "enter to confirm" << std::endl;
			getchar();
			robot_candevice.enable_device(can_name, motor_id);
			robot_candevice.set_motor_pvt_command(can_name, motor_id, &cmd);
		}
		usleep(100000);
		std::cout << "can name: " << can_name << std::endl;
		robot_candevice.get_motor_pvt(can_name, motor_id, &mt_data);
		std::cout << "p: " << mt_data.q << " v: " << mt_data.qd << " t: " << mt_data.tau << std::endl;
		// motor_data_pvt_all = robot_candevice.get_motor_data_all();
		// for (auto &kv : *motor_data_pvt_all) {
		// 	int can_fd = kv.first;
		// 	for (auto &kv2 : kv.second) {
		// 		int motor_id = kv2.first;
		// 		st_motor_data *motor_data = kv2.second;
		// 		printf("can_name: %s, motor_id: %d, pos: %f, qd: %f, tau: %f\n",
		// 			can_name.c_str(), motor_id, motor_data->q, motor_data->qd, motor_data->tau);
		// 	}
    }
	
	robot_candevice.disable_devices_all();
	robot_candevice.close_devices();
}


void test_seenpin_pos_sync()
{
	std::unordered_map<int, std::unordered_map<int, st_motor_data*>> *motor_data_pvt_all;

	std::string config_file = "/home/facri/Desktop/FACRI_SDK/test.yaml";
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
		// motor_data_pvt_all = robot_candevice.get_motor_data_all();
		// for (auto &kv : *motor_data_pvt_all) {
		// 	int can_fd = kv.first;
		// 	for (auto &kv2 : kv.second) {
		// 		int motor_id = kv2.first;
		// 		st_motor_data *motor_data = kv2.second;
		// 		printf("can_name: %s, motor_id: %d, pos: %f, qd: %f, tau: %f\n",
		// 			can_name.c_str(), motor_id, motor_data->q, motor_data->qd, motor_data->tau);
		// 	}
    }
	
	robot_candevice.disable_devices_all();
	robot_candevice.close_devices();
}

int test_taihu() {
    std::string config_file = "/home/yzt/humanoid/CAN/FACRI_SDK/test.yaml";
    std::string can0 = "can0";
    RobotCANDevice robot_candevice(config_file);
    robot_candevice.enable_devices_all();
    getchar();
    while(1)
    {
        for(int i = 0; i < 7; i++)
        {
            if(i == 1 || i == 4)
            {
                robot_candevice.set_motor_position(can0, i, 0.3);
            }
            usleep(500000);
        }
        sleep(1);

        for(int i = 0; i < 7; i++)
        {
            if(i == 1 || i == 4)
            {
                robot_candevice.set_motor_position(can0, i, -0.2);
            }
            usleep(500000);
        }
        sleep(1);

    }
    robot_candevice.disable_devices_all();
    return 0;
}


int test_th() 
{
    std::string can_dev_name;
    std::cout << "input can device name: ";
    std::cin >> can_dev_name;
    int fd = 0;
    int can_id = 0x02;
    int ret = can_init_for_unblk_socketcan(&fd, can_dev_name.c_str(), 1000000);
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

    th::MotorControl motor_control(fd);
    motor_control.add_motor(can_id, 101.0);
    motor_control.set_control_mode(can_id, th::MODE_CYCLIC_SYNC_POSITION);
    motor_control.Enable_controlword(can_id);
    
    while(true)
    {
        std::cout << "input pos: ";
        std::string input;
        std::getline(std::cin, input);
        if(input == "exit" || input == "Exit" || input == "Quit" || input == "q")
        {
            break;
        }
        std::stringstream ss(input);
        double pos;
        ss >> pos;
        motor_control.position_set(can_id, pos);

        double curr_pos = motor_control.get_motor(can_id)->get_current_pos();
        bool is_enabled = motor_control.get_motor(can_id)->is_enabled();
        std::cout << "is_enabled: " << is_enabled << std::endl;
	    std::cout << "curr_pos: " <<  curr_pos << std::endl;
    }
    motor_control.Stop_controlword(can_id);
    return 0;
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