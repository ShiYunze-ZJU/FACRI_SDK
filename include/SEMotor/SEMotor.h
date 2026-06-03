#ifndef SEMOTOR_RW_API_H
#define SEMOTOR_RW_API_H

#include <stdint.h>
#include <stdbool.h>
#include <pthread.h>
#include <sys/types.h>
#include <unistd.h>
#include <unordered_map>
#include <linux/can.h>
#include <memory>
#include <iostream>
#include <chrono>
#include <vector>
#include <thread>
#include <mutex>
#include <algorithm>  
#include <atomic> 

#define MOTOR_Set_Test                0x00      //测试，无实际用途

#define MOTOR_OR_Error                0x01      //错误信息
/*电机可观测信号*/
#define MOTOR_OR_Ia                   0x02      //A相电流
#define MOTOR_OR_Ib                   0x03      //B相电流
#define MOTOR_OR_Ic                   0x04      //C相电流
#define MOTOR_OR_Id                   0x05      //D轴电流
#define MOTOR_OR_Iq                   0x06      //Q轴电流
#define MOTOR_OR_Vbus                 0x07      //总线电压
#define MOTOR_OR_Vd                   0x08      //D轴电压
#define MOTOR_OR_Vq                   0x09      //Q轴电压
#define MOTOR_OR_Te                   0x0A      //电磁转矩
#define MOTOR_OR_Angel                0x0B      //电角度
#define MOTOR_OR_We                   0x0C      //电角速度
#define MOTOR_OR_temperature          0x0D      //电机温度
#define DRIVE_OR_temperature          0x0E      //驱动温度
#define MOTOR_OR_angle                0x0F      //角度
#define MOTOR_OR_velocity             0x10      //角速度
#define MOTOR_OR_torque               0x11      //扭矩
#define MOTOR_OR_error_register       0x12      //电机错误信息寄存器1 + 2
#define MOTOR_OR_error_history_register  0x13      //电机错误历史信息寄存器1 + 2


#define MOTOR_OW_Save_Patemeter       0x2A        //将参数存入FLASH
#define MOTOR_OW_Clear_Fault          0x2B        //清除错误

/*电机电气参数*/
#define MOTOR_WR_LD                   0x40        //电机d轴电感
#define MOTOR_WR_LQ                   0x41        //电机q轴电感
#define MOTOR_WR_FLUX                 0x42        //电机转子磁链
#define MOTOR_WR_RESISTANCE           0x43        //电机相电阻
/*电机机械参数*/
#define MOTOR_WR_GR                   0x44        //电机减速比 1.0-32.0
#define MOTOR_WR_J                    0x45        //电机转动惯量
#define MOTOR_WR_B                    0x46        //粘滞系数
#define MOTOR_WR_P                    0x47        //电机极对数
#define MOTOR_WR_Tf                   0x48        //静摩擦力矩
#define MOTOR_WR_KT_OUT               0x49        //电机电磁转矩系数 0.1 - 10.0 A/NM
/*可读写其他参数*/
#define MOTOR_WR_Major                0x50      //电机型号
#define MOTOR_WR_CAN_ID               0x51      //设置CANID，其中CANID范围1-15
#define MOTOR_WR_Current_Risetime     0x52      //电机电流环响应时间 单位us 最小值为：0.345*MOTOR_LD/MOTOR_RESISTANCE * 1e6
#define MOTOR_WR_Max_Angle            0x53      //限位最大角度 单位弧度
#define MOTOR_WR_Min_Angle            0x54      //限位最小角度 单位弧度
#define MOTOR_WR_Angle_Limit_Switch   0x55      //角度限位开关 0或1
#define MOTOR_WR_Current_Limit        0x56      //最大电流限制 0-60A
#define MOTOR_WR_CAN_Timeout          0x57      //CAN通信中,Timeout个周期未收到CAN信号，电机进入失能模式
#define MOTOR_WR_ECAT_ID              0x58      //设置ECAT_ID，其中ECAT_ID范围0-255
#define MOTOR_WR_temp_Protection      0x59      //电机温度保护阈值,为0时表示关闭温度保护
#define DRIVER_WR_temp_Protection     0x5A      //驱动温度保护阈值,为0时表示关闭温度保护
#define MOTOR_WR_CONTROL_MODE         0x5B      //控制模式，0阻抗控制 1速度控制 2位置控制
#define MOTOR_WR_Velfilter_constant   0x5C      //角速度低通滤波常数
#define MOTOR_WR_CAN_REPLY_ID         0x5D      //CAN返回ID号
#define MOTOR_WR_CAN_REPLY_MAX_ANGLE  0x5E      //CAN返回最大角度
#define MOTOR_WR_CAN_REPLY_MAX_Velocity  0x5F      //CAN返回最大角速度
#define MOTOR_WR_CAN_REPLY_MAX_Torque    0x60      //CAN返回最大扭矩
#define MOTOR_WR_CAN_REPLY_MAX_KP     0x61      //CAN控制最大P值
#define MOTOR_WR_CAN_REPLY_MAX_KD     0x62      //CAN控制最大D值
#define MOTOR_WR_VOLTAGE_MAX        0x63       //电机最大电压值

#define P_MIN -12.5f
#define P_MAX 12.5f
#define V_MIN -14.0f
#define V_MAX 14.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 100.0f
#define KI_MIN 0.0f
#define KI_MAX 10000.0f
#define T_MIN -200.0f
#define T_MAX 200.0f

//特殊参数:
#define MOTOR_STRAT  0xFC
#define MOTOR_STOP  0xFD
#define MOTOR_ANGLE_ZERO  0xFE
#define MOTOR_CHANGE_ID  0xF9
#define MOTOR_ANGLE_CORRECTION  0xF7
#define MOTOR_ABSOLUTE_POSITION_CORRECT  0xF6
#define MOTOR_CLEAR_ERROR  0xF4
#define MOTOR_PARAMETER_DECERN  0xed

namespace semotor
{


typedef struct
{
    bool is_fault = false;     // 是否有故障发生
    bool is_enable = false;     // 是否使能电机
    float voltage_v = 0.0f;     // #define MOTOR_OR_Vbus                 0x07      //总线电压
    float temperature = 0.0f;     // #define MOTOR_OR_temperature          0x0D      //电机温度
} MOTOR_STATUS;

typedef enum
{
    MODE_MIT = 0,   //阻抗控制
    MODE_SPEED_CONTROL = 1,   //速度控制
    MODE_POSITION_CONTROL = 2,   //位置控制
}ControlMode;




typedef union
{
	uint8_t uValue[4];
	float fValue;
}unionFloat;


typedef struct 
{
    float _position = 0.0f;
    float _speed = 0.0f;
    float _thrust = 0.0f;
    float _kp = 0.0f;
    float _kd = 0.0f;
    float _vki = 0.0f;
    float _vkp = 0.0f;
}SEMotor_CMD;

float uint_to_float(int x_int, float x_min, float x_max, int bits) ;
unsigned int float_to_uint(float x, float x_min, float x_max, int bits) ;


class Motor
{
public:
    Motor(uint8_t socketcan_fd, uint8_t id):_socketcan_fd(socketcan_fd),_can_id(id){};
    ~Motor(){};
    bool semotor_is_enable(){return _is_enable;}
    bool semotor_is_fault(){return _status.is_fault;}
    int semotor_enable_motor();
    int semotor_disable_motor();
    int semotor_set_motor_zero();
    int semotor_position_correction();
    int semotor_absolute_position_correct();
    int semotor_clear_error();
    int reset_canid(int id);

    int save_parameter2flash(int id);

    int semotor_set_pvt_cmd(float position, float speed, float thrust, float kp, float kd);
    int semotor_set_position(float position, float kp = 10.0f, float kd = 1.0f, float vkp = 5.0f, float vki = 10.0f);
    int semotor_set_speed(float speed);

    int semotor_set_pvt_cmd();

    int semotor_set_control_mode(int mode);
    int semotor_get_control_mode(){return _control_mode;}

    float semotor_get_position(){return _position;}
    float semotor_get_speed(){return _speed;}
    float semotor_get_torque(){return _torque;}
    void set_feadback_data(float position, float speed, float torque)
    {
        _position = position;
        _speed = speed;
        _torque = torque;
    }
    void set_feedback_status_is_fault(bool is_fault)
    {
        _status.is_fault = is_fault;
    }
    void set_feedback_status_voltage_v(float voltage_v)
    {
        _status.voltage_v = voltage_v;
    }
    void set_feedback_status_temperature(float temperature)
    {
        _status.temperature = temperature;
    }
    void set_feedback_status_is_enable(bool is_enable)
    {
        _status.is_enable = is_enable;
    }
private:
    uint8_t _socketcan_fd;
    uint8_t _can_id;
    bool _is_enable = false;
    int _control_mode = -1;
    float _position = 0.0f;
    float _speed = 0.0f;
    float _torque = 0.0f;

    SEMotor_CMD _cmd;
    MOTOR_STATUS _status;
    void float2bag(float parameter,uint8_t RW,uint8_t type,uint8_t id);
    float u8Arry2float(uint8_t *data, uint8_t key);
    // float uint_to_float(int x_int, float x_min, float x_max, int bits);
    void set_motor_para_bt(float p1,float p2,float p3,float p4,float p5,int model,int id);
    // unsigned int float_to_uint(float x, float x_min, float x_max, int bits);
    float unpack_cmd(uint8_t *data);

};

class SEMotor_Control
{
public:
    SEMotor_Control(int socketcan_fd);
    ~SEMotor_Control();
    void add_motor(int joint_id);
    

    std::vector<int> query_canid(void);
    

    std::shared_ptr<Motor> get_motor(int id){return motors[id];};

    std::unordered_map<int, std::shared_ptr<Motor>> motors; /* 电机ID-电机对象映射 */

private:
    
    int socketcan_fd_;
    /* receive thread setting */
    float received_frequency_ = 500.0; /* 接收线程运行频率，单位：Hz */
    int thread_priority_ = 93;
    std::atomic<bool> terminate_receiver_thread_ = false;
    bool receiver_thread_running_ = false;
    pthread_t receiver_thread_id_{};
    void canframeCallback(const can_frame &frame);
    void start_receiver_thread(){receiver_thread_running_ = true;}
    void stop_receiver_thread(){receiver_thread_running_ = false;}
    bool startReceiverThread(int thread_priority);
    static void *ema_receiver_thread(void *argv);
    mutable std::mutex mutex_;
};



}
#endif