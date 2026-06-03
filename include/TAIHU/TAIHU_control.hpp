#ifndef TAIHU_CONTROL_HPP
#define TAIHU_CONTROL_HPP

#include "TAIHU_protocol.hpp"
#include <stdio.h>
#include <mutex>
#include <vector>
#include <iostream>
#include <string>
#include <memory>
#include <unordered_map>
#include <pthread.h>
#include <chrono>
#include <atomic> 
#include <thread>

#define STATUS_READY_SWITCH_ON  0x0001  // Bit 0                                               
#define STATUS_SWITCHED_ON      0x0002  // Bit 1                                               
#define STATUS_OP_ENABLED       0x0004  // Bit 2                                               
#define STATUS_FAULT            0x0008  // Bit 3                                               
#define STATUS_VOLTAGE_ENABLED  0x0010  // Bit 4                                               
#define STATUS_QUICK_STOP       0x0020  // Bit 5 (0=激活)                                      
#define STATUS_SWITCH_ON_DISABLED 0x0040 // Bit 6                                              
#define STATUS_WARNING          0x0080  // Bit 7                                               
#define STATUS_REMOTE           0x0200  // Bit 9                                               
#define STATUS_TARGET_REACHED   0x0400  // Bit 10                                              
#define STATUS_INTERNAL_LIMIT   0x0800  // Bit 11


// 将弧度转换为脉冲数(电机的位置单位是cnt)
/* radians 弧度数， mechanical_ratio  电机减速比 */
namespace th
{
class Motor
{
private:
	double current_pos_ = 0.0;
	double current_vel_ = 0.0;
	double current_torque_ = 0.0;
	uint16_t status_word_ = 0;
	uint8_t node_id_;
	double gear_reduction_ratio_;
public:
	Motor(uint8_t node_id, double gear_reduction_ratio){
		node_id_ = node_id;
		gear_reduction_ratio_ = gear_reduction_ratio;
	}
	~Motor(){};
	double get_current_pos(){return current_pos_;}
	double get_current_vel(){return current_vel_;}
	double get_current_torque(){return current_torque_;}
	double get_reduction_ration(){return gear_reduction_ratio_;}
	bool is_fault(){return (status_word_ & STATUS_FAULT) != 0;}
	bool is_enabled(){return (status_word_ & STATUS_OP_ENABLED) != 0;}

	void save_callback_data(double pos, double vel, double torque, uint16_t statusword){
		
		current_pos_ = pos;
		current_vel_ = vel;
		current_torque_ = torque;
		status_word_ = statusword;
	}
	uint16_t get_statusword(){return status_word_;}
};

class MotorControl
{
public:
	MotorControl(int socket_fd);
	~MotorControl();
	int add_motor(uint8_t node_id, float gear_reduction_ratio);
	std::shared_ptr<Motor> get_motor(uint8_t node_id){return motors[node_id];};
	std::vector<int> query_joint_ids();
	int reset_fault(uint8_t node_id);
	int Enable_controlword(uint8_t node_id);
	int Stop_controlword(uint8_t node_id);
	//控制模式设置
	void set_control_mode(uint8_t node_id, uint8_t mode_select);
	// 周期速度模式的速度设置
	void velocity_set(uint8_t node_id, uint32_t velocity);
	// 把当前位置设置为0，无论轮廓位置还是周期位置模式都需要设置目标位置
	void set_zero_point(uint8_t node_id);



	// 设置指令
	void position_set(uint8_t node_id, float radians);
	// 设置加速度：0.01 转每秒/每毫秒
	void velocity_add(uint8_t node_id, uint32_t data);
	// 轮廓速度或最大轮廓速度设置
	void profile_velocity(uint8_t node_id, uint32_t data);
	//  轮廓减速度设置
	void velocity_diff(uint8_t node_id, uint32_t data);
	// 轮廓速度设置
	void profile_velocity_set(uint8_t node_id, uint32_t data);
	
	int get_current_state(){return current_state;}
	// 周期速度模式，速度设置为0
	void zero_velocity_set(uint8_t node_id);
	void zero_position_set(uint8_t node_id);
	void send_sync(){sync->send_SYNC();}
	
	// 相对位置设置
	void position_set_relative(uint8_t node_id, float radians);
	
	void position_set_radians(uint8_t node_id, float radians, float mechanical_ratio);
	void position_set_pulses(uint8_t node_id, uint32_t pulses);
	void position_set_radians_immediately(uint8_t node_id, double radians, bool is_relative, float mechanical_ratio);
	
	int get_statusword_sdo(uint8_t node_id, uint32_t *data);
	int get_velocity_sdo(uint8_t node_id, double *velocity_radians, double mechanical_ratio);
	int get_velocity_pdo(uint8_t node_id, SYNC &sync, double *velocity_radians, uint16_t *statusword, double mechanical_ratio);
	int get_position_sdo(uint8_t node_id, double *position_radians, double mechanical_ratio);
	int get_position_pdo(uint8_t node_id, double *position_radians, uint16_t *temp, double mechanical_ratio);

	void requestAllDataPDO(SYNC &sync);
	void pdo_remapp_for_nodeid(uint8_t node_id);

	/* receive thread setting */
    float received_frequency_ = 200.0;  /* 接收线程运行频率，单位：Hz */
    int thread_priority_ = 93;
    std::atomic<bool> terminate_receiver_thread_ = false;
    bool receiver_thread_running_ = false;
    pthread_t receiver_thread_id_{};

    void canframeCallback(const can_frame& frame);
    bool startReceiverThread(int thread_priority);
    void start_receiver_thread(){receiver_thread_running_ = true;}
    void stop_receiver_thread(){receiver_thread_running_ = false;}
    static void* taihu_receiver_thread(void* argv);
    mutable std::mutex mutex_;
	

private:
	// 创建 SDO 和 PDO 对象
	std::shared_ptr<SDO> sdo;
	std::shared_ptr<PDO> pdo;
	std::shared_ptr<NMT> nmt;
	std::shared_ptr<SYNC> sync;
	
	std::unordered_map<int, std::shared_ptr<Motor>> motors;
	uint8_t _mode_select;
	int socket_fd_;
	
	int32_t radiansToPulses(double radians, double mechanical_ratio);
	// 将脉冲数转换为弧度, 大电机的减速比为101,小电机的减速比为81
	static double PulsesToradians(int32_t pulses, double mechanical_ratio);
	// 将rad/s转换为 rpm/s
	/* radians 弧度数， mechanical_ratio  电机减速比 */
	static int32_t radiansToRps(double radians, float mechanical_ratio);
	/* rps100 转*0.01/s, mechanical_ratio 电机减速比*/
	static double RpsToRadians(int32_t rps100, double mechanical_ratio);
};
};
#endif
