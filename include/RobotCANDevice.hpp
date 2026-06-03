#ifndef __ROBOT_CAN_DEVICE_HPP__
#define __ROBOT_CAN_DEVICE_HPP__

#include <vector>
#include <unordered_map>
#include <string>
#include <yaml-cpp/yaml.h>
#include "TAIHU/TAIHU_protocol.hpp"
#include "TAIHU/TAIHU_control.hpp"
#include "socketCAN/socketcanblk.hpp"
#include "socketCAN/socketcanunblk.hpp"
#include "EMA/EMA_protocol.hpp"
#include "EHA/EHA_protocol.hpp"
#include "SEENPIN/SEENPIN_protocol.hpp"
#include "DAMIAO/DAMIAO_protocol.hpp"
#include "SEMotor/SEMotor.h"

/* 定义CAN设备类型 */

#define DEG2RAD 0.017453292519943295
#define RAD2DEG 57.29577951308232     
#define RPM2RAD_PER_S 0.10471975511965977   // rpm to rad/s
#define RAD_PER_S2RPM 9.54929658551372   // rad/s to rpm

typedef enum
{
    E_TAIHU_DEVICE = 0,
    E_EHA_DEVICE = 1,
    E_EMA_DEVICE = 2,
    E_SEENPIN_DEVICE = 3,
    E_DAMIAO_DEVICE = 4,
    E_SEMOTOR_DEVICE = 5
} E_CAN_DEVICE_TYPE;

typedef struct
{
    float q;    /* 位置 直线单位m，旋转单位弧度 -pi ~ pi */
    float qd;   /* 速度 单位m/s 或 rad/s */
    float tau;  /* 力 扭矩 单位 N Nm */
} st_motor_data;

typedef struct
{
    float motor_temp;    /* 电机温度 单位℃ */
    float drive_temp;   /* 驱动器温度 单位℃ */
    float voltage;   /* 电压 单位V */
    float current;  /* 电流 单位A */
    float power;  /* 功率 单位W */
} st_motor_info;

/*
 * RX from motor command message
 */
typedef struct
{
    float q_des;    /* 位置指令 直线单位m，旋转单位弧度 -pi ~ pi */
    float qd_des;   /* 速度指令 单位m/s 或 rad/s */
    float kp;       /* 位置比例增益 */
    float kd;       /* 速度积分增益 */
    float tau_ff;   /* 扭矩前馈项 */
} st_motor_cmd;


/*
 * TX to motor data message  【电机反馈：上位机 → 控制器】
 */
struct motor_data_12dof
{
    float q[12];     // 当前位置
    float qd[12];    // 当前速度
    float tau[12];   // 当前力矩

    // 清零函数
    void zero()
    {
        for (int i = 0; i < 12; i++)
        {
            q[i] = 0.0f;
            qd[i] = 0.0f;
            tau[i] = 0.0f;
        }
    };

    // 构造函数（必须和结构体名一样）
    motor_data_12dof()
    {
        zero();
    };
} ;

/*
 * RX from motor command message 【电机指令：控制器 → 电机】
 */
struct motor_command_12dof
{
    float q_des[12];   // 目标位置
    float qd_des[12];  // 目标速度
    float kp[12];      // 刚度
    float kd[12];      // 阻尼
    float tau_ff[12];  // 前馈力矩

    void zero()
    {
        for (int i = 0; i < 12; i++)
        {
            q_des[i] = 0.0f;
            qd_des[i] = 0.0f;
            kp[i] = 0.0f;
            kd[i] = 0.0f;
            tau_ff[i] = 0.0f;
        }
    };

    // 构造函数（必须和结构体名一样）
    motor_command_12dof()
    {
        zero();
    };
};

class RobotCANDevice
{
public:
    RobotCANDevice(std::string &yamlConfigFilePath)
    {
        loadRLConfig(yamlConfigFilePath);
        init_devices();
    }
    ~RobotCANDevice()
    {
        // distroy_motor_data_all();
        close_devices();
        delete _12dof_data;
    }

    /* 12dof 设备相关功能，非常定制化的 不同的CAN线采用了不同的CAN协议 */
    void enable_devices_all();   /* 使能can devices */
    void disable_devices_all();   /* 失能can devices */
    std::unordered_map<int, std::unordered_map<int, st_motor_data*>>* get_motor_data_all();   /* 获取所有设备的电机数据 */
    std::unordered_map<int, std::unordered_map<int, st_motor_info*>>* get_motor_info_all();   /* 获取所有设备的电机状态 */
    void set_zeropoint_devices_all();   /* 设置所有设备的零点 */

    std::vector<float> get_position_all();   /* 获取所有设备的位置 */

    void set_motor_pvt_command(int socketcan_fd, int can_id, st_motor_cmd *cmd);   /* 设置电机指令 */
    void set_motor_position(int socketcan_fd, int can_id, float position);   /* 设置电机位置 */
    void set_motor_velocity(int socketcan_fd, int can_id, float velocity);   /* 设置电机速度 */
    void set_motor_torque(int socketcan_fd, int can_id, float torque);   /* 设置电机扭矩 */
    void set_motor_zeropoint(int socketcan_fd, int can_id);   /* 设置电机零点 */

    void set_motor_pvt_command(std::string can_name, int can_id, st_motor_cmd *cmd);   /* 设置电机指令 */
    void set_motor_position(std::string can_name, int can_id, float position);   /* 设置电机位置 */
    void set_motor_velocity(std::string can_name, int can_id, float velocity);   /* 设置电机速度 */
    void set_motor_torque(std::string can_name, int can_id, float torque);   /* 设置电机扭矩 */
    void set_motor_zeropoint(std::string can_name, int can_id);   /* 设置电机零点 */


    void distroy_motor_data_all();   /* 销毁所有设备的电机数据 */


    /* 一些通用功能 */
    void init_devices(void);   /* 初始化所有的can device */
    void close_devices(void);  /* 关闭所有设备 */

    void enable_device(int socketcan_fd, int can_id);   /* 使能can device */
    void disable_device(int socketcan_fd, int can_id);   /* 失能can device */
    bool is_motor_fault(int socketcan_fd, int can_id);   /* 判断电机是否故障 */

    void enable_device(std::string can_name, int can_id);   /* 使能can device */
    void disable_device(std::string can_name, int can_id);   /* 失能can device */
    bool is_motor_fault(std::string can_name, int can_id);   /* 判断电机是否故障 */
    
    
    float get_position(int socketcan_fd, int can_id);   /* 获取位置 */
    float get_velocity(int socketcan_fd, int can_id);   /* 获取速度 */
    float get_torque(int socketcan_fd, int can_id);   /* 获取扭矩 */
    void get_motor_pvt(int socketcan_fd, int can_id, st_motor_data *data);    /* 获取电机数据 position, velocity, torque */
    void get_motor_info(int socketcan_fd, int can_id, st_motor_info *info);    /* 获取电机数据 temperature, voltage, current, power, drive_temp */

    float get_position(std::string can_name, int can_id);   /* 获取位置 */
    float get_velocity(std::string can_name, int can_id);   /* 获取速度 */
    float get_torque(std::string can_name, int can_id);   /* 获取扭矩 */
    void get_motor_pvt(std::string can_name, int can_id, st_motor_data *data);    /* 获取电机数据 position, velocity, torque */
    void get_motor_info(std::string can_name, int can_id, st_motor_info *info);    /* 获取电机数据 temperature, voltage, current, power, drive_temp */



    /* 自由度的映射，分别确定是哪条can线，以及can id */
    std::unordered_map<int, std::string> _dof2dev_name;   /* 自由度 -> can线 */
    std::unordered_map<int, int> _dof2idx;   /* 自由度 -> can id */
    int _dof_num;   /* 自由度数量 */

    void set_dof_pvt_command(int dof_id, st_motor_cmd *cmd);   /* 设置自由度指令 */
    void set_dof_position(int dof_id, float position);   /* 设置自由度位置 */
    void set_dof_velocity(int dof_id, float velocity);   /* 设置自由度速度 */
    void set_dof_torque(int dof_id, float torque);   /* 设置自由度扭矩 */
    void set_dof_zeropoint(int dof_id);            /* 设置自由度零点 */
    void get_dof_pvt(int dof_id, st_motor_data *data);    /* 获取自由度数据 position, velocity, torque */

    void set_pvt_command_12dof(motor_command_12dof *cmd);  /* 设置12个自由度 */
    std::vector<bool> is_motor_fault_12dof();   /* 判断12个自由度是否故障 */
    motor_data_12dof* get_pvt_data_12dof();  /* 获取12个自由度状态信息 */
    bool enable_devices_12dof();   /* 使能12个自由度 */
    bool disable_devices_12dof();   /* 失能12个自由度 */

    int get_dof(){return _dof_num;};   /* 获取yaml配置文件中的自由度数量 */


    std::shared_ptr<th::MotorControl> get_taihu_MotorControl(std::string can_name){return _th_controls[_canname2canfd[can_name]];}
    std::shared_ptr<EHA::EHA_Control> get_EHA_Control(std::string can_name){return _eha_controls[_canname2canfd[can_name]];}
    std::shared_ptr<EMA::EMA_Control> get_EMA_Control(std::string can_name){return _ema_controls[_canname2canfd[can_name]];}    
    std::shared_ptr<damiao::Motor_Control> get_damiao_Control(std::string can_name){return _fd2damio_motors[_canname2canfd[can_name]];}
    std::shared_ptr<seenpin::SEENPIN_Control> get_seenpin_Control(std::string can_name){return _seenpin_controls[_canname2canfd[can_name]];}
    std::shared_ptr<semotor::SEMotor_Control> get_semotor_Control(std::string can_name){return _fd2semotor_motors[_canname2canfd[can_name]];}

private:
    /* 配置文件相关 */
    bool loadRLConfig(std::string &yamlConfigFilePath);   /* 加载配置文件 */


    /* 设备相关 name -> others */
    std::vector<std::string> _dev_names;   /* 设备名称 */
    std::unordered_map<std::string, std::unordered_map<int, std::string>> _candev_map_str;  /* can线 -> canid -> devtype(string) */
    std::unordered_map<std::string, std::unordered_map<int, int>> _candev_map_int;  /* can线 -> canid -> devtype(int) */


    std::unordered_map<std::string, std::vector<int>> _canname2canids;
    std::unordered_map<std::string, int> _canname2canfd;
    std::unordered_map<std::string, int> _canname2bitrate;
    std::unordered_map<std::string, std::string> _canname2cantype;  /* can线 -> cantype(string) */


    /* 设备相关 fd -> others */
    std::unordered_map<int, std::vector<int>> _canfd2canids;
    std::unordered_map<int, std::unordered_map<int, int>> _canfd2candev_map_int;  /* can fd -> canid -> devtype(int) */
    // std::unordered_map<int, std::unordered_map<int, st_motor_data*>> _motor_data_pvt;   /* can fd -> canid -> ratio */
    std::unordered_map<int, std::unordered_map<int, st_motor_info*>> _motor_info;   /* can fd -> canid -> motor_info */


    /* taihu device 相关 */
    std::unordered_map<int, std::shared_ptr<th::MotorControl>> _th_controls;
    std::unordered_map<int, double> _taihu_id2ratio;
    
    /* eha device 相关 */
    std::unordered_map<int, std::shared_ptr<EHA::EHA_Control>> _eha_controls;   /* can fd -> EHA_Control */


    /* ema device 相关 */
    std::unordered_map<int, std::shared_ptr<EMA::EMA_Control>> _ema_controls;   /* can fd -> EMA_Control */


    /* damiao 相关 */
    std::unordered_map<int, std::shared_ptr<damiao::Motor_Control>> _fd2damio_motors;
    damiao::Control_Mode _damiao_mode = damiao::MIT_MODE;
    damiao::DM_Motor_Type _damiao_type = damiao::DM4310_48V;
    int _damiao_mstid = 0x0;

    /* seenpin 新剑相关 */
    std::unordered_map<int, std::shared_ptr<seenpin::SEENPIN_Control>> _seenpin_controls;   /* can fd -> Seenpin_Control */


    /* semotor 相关 */
    std::unordered_map<int, std::shared_ptr<semotor::SEMotor_Control>> _fd2semotor_motors;   /* can fd -> semotor_Control */

    /* 12个自由度状态信息 */
    motor_data_12dof *_12dof_data;
    bool _12dof_enabled = false;

public:
    bool is_12dof_enabled(){return _12dof_enabled;};   /* 获取12个自由度是否使能 */ 
};


#endif
