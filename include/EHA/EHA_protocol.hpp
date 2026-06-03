#ifndef EHA_PROTOCOL_HPP
#define EHA_PROTOCOL_HPP

#include <cstdint>
#include <linux/can.h>
#include <unordered_map>
#include <memory>
#include <mutex>
#include <vector>
#include <atomic> 
#include <pthread.h>


//EHA协议，can0通信open的文件描述
extern int can0_ehasocket_fd;


namespace EHA {


// 电机模式枚举（uint3，0-7）
enum EHA_MotorMode {
    EHA_MODE_STANDBY = 0x00,    // 待机模式（协议规定控制指令默认0x00）
    EHA_MODE_POSITION = 0x01,    // 位置闭环模式
    EHA_MODE_TORQUE = 0x02,      // 力矩模式
    EHA_MODE_BRAKE = 0x03,      // 刹车模式（反馈默认0x01）
    EHA_MODE_ENABLE = 0x04,      // 使能模式（反馈默认0x02）  协议里没有，用于使能电机
    EHA_MODE_DISABLE = 0x05     // 禁用模式（反馈默认0x03）
};

// 关节控制指令（8字节，严格按位数定义）
typedef struct {
    uint8_t motor_mode;       // uint3（0-7）
    float kp_phy;             // 物理值，对应协议uint12（0-4095）
    float kd_phy;             // 物理值，对应协议uint9（0-511）
    float pos_phy_mm;         // 物理值，对应协议uint12（0-4095）
    float spd_phy_mms;        // 物理值，对应协议uint12（0-4095）
    float feedforward_phy_N;  // 物理值，对应协议uint16（0-65535）
} EHA_JointControlCmd;

/*
#pragma pack(push, 1)
typedef union  {
    uint8_t data[8];  // 整体8字节数据（用于CAN帧发送）
    
    struct {
        uint32_t motor_mode : 3;    // 电机模式（uint3，0-7，对应0x00）
        uint32_t kp : 12;           // 参数KP（uint12，0-4095，对应0.0f-500.0f）
        uint32_t kd : 9;            // 参数KD（uint9，0-511，对应0.0f-5.0f）
        uint32_t pos_desired : 12;  // 期望位置（uint12，0-4095，对应-35mm-35mm）
        uint32_t spd_desired : 12;  // 期望速度（uint12，0-4095，对应-600mm/s-600mm/s）
        uint32_t feedforward : 16;  // 前馈力（uint16，0-65535，对应-14000N-14000N）
    } bits;  // 位域拆分（总位数3+12+9+12+12+16=64位=8字节）
}UN_EHA_JointControlCmd;
#pragma pack(pop)
*/

//预案，控制电机时，通过位域定义的UN_EHA_JointControlCmd如果有问题可以使用如下定义，记得使用函数中的else部分
#pragma pack(push, 1)
typedef union  {
    uint8_t data[8];  // 整体8字节数据（用于CAN帧发送）
}UN_EHA_JointControlCmd;
#pragma pack(pop)  

// 关节反馈参数（8字节，严格按位数定义）
typedef struct {
    uint8_t motor_mode;       // uint3（0-7，协议规定反馈默认0x01）
    uint8_t error_code;       // uint3（0-7）
    float pos_phy_mm;         // 物理值，对应协议uint12（0-4095）
    float spd_phy_mms;        // 物理值，对应协议uint12（0-4095）
    float force_phy_N;        // 物理值，对应协议uint16（0-65535）
    uint8_t motor_temp;       // uint8（0-255）
    uint8_t mos_temp;         // uint8（0-255）
} EHA_JointFeedback;
       


#pragma pack(push, 1)
typedef union {
    uint8_t data[8];  // 8字节CAN数据
} UN_EHA_JointFeedback;
#pragma pack(pop)

// 电机ID查询指令（4字节）
typedef struct {
    uint8_t magic[2];         // 0xFF,0xFF（2字节）
    uint8_t cmd;              // 0x82（1字节）
    uint8_t reserved;         // 预留（1字节，总4字节）
} EHA_IdQueryCmd;


// 电机ID查询指令联合体（4字节，协议位域）
#pragma pack(push, 1)
typedef union {
    uint8_t data[4];  // 4字节CAN数据

    struct {
        uint8_t magic0;  // 固定0xFF（uint8）
        uint8_t magic1;  // 固定0xFF（uint8）
        uint8_t cmd;     // 指令0x82（uint8）
        uint8_t reserved; // 预留（uint8）
    } bits;  // 总位数：8*4=32位（4字节）
} UN_EHA_IdQueryCmd;
#pragma pack(pop)

// 电机ID查询反馈（4字节）
typedef struct {
    uint8_t magic[2];         // 0xFF,0xFF（2字节）
    uint8_t resp;             // 0x01（1字节）
    uint8_t motor_id;         // 电机ID（uint8，0-255，1字节）
} EHA_IdQueryResp;

// 电机ID查询反馈联合体（4字节，协议位域）
#pragma pack(push, 1)
typedef union {
    uint8_t data[5];  // 4字节CAN数据

    struct {
        uint8_t magic0;  // 固定0xFF（uint8）
        uint8_t magic1;  // 固定0xFF（uint8）
        uint8_t resp;    // 响应0x01（uint8）
        uint16_t motor_id; // 电机ID（uint8）
    } bits;  // 总位数：8*4=32位（4字节）
} UN_EHA_IdQueryResp;
#pragma pack(pop)

// 电机ID重置指令（6字节）
typedef struct {
    uint8_t magic[2];         // 0xFF,0xFF（2字节）
    uint8_t cmd;              // 0x83（1字节）
    uint8_t reserved[3];      // 预留（3字节，总6字节）
} EHA_IdResetCmd;

// 电机ID重置指令联合体（6字节，协议位域）
#pragma pack(push, 1)
typedef union {
    uint8_t data[6];  // 6字节CAN数据

    struct {
        uint8_t magic0;   // 固定0xFF（uint8）
        uint8_t magic1;   // 固定0xFF（uint8）
        uint8_t cmd;      // 指令0x83（uint8）
        uint8_t reserved0; // 预留（uint8）
        uint8_t reserved1; // 预留（uint8）
        uint8_t reserved2; // 预留（uint8）
    } bits;  // 总位数：8*6=48位（6字节）
} UN_EHA_IdResetCmd;
#pragma pack(pop)

// 电机ID重置反馈（6字节，成功时）
typedef struct {
    uint8_t magic[2];         // 0xFF,0xFF（2字节）
    uint8_t resp;             // 0x02（1字节）
    uint8_t status;           // 0=成功（uint3，0-7，1字节）
    uint8_t reserved[2];      // 预留（2字节，总6字节）
} EHA_IdResetResp;

// 电机ID重置反馈联合体（6字节，协议位域）
#pragma pack(push, 1)
typedef union {
    uint8_t data[6];  // 6字节CAN数据

    struct {
        uint8_t magic0;   // 固定0xFF（uint8）
        uint8_t magic1;   // 固定0xFF（uint8）
        uint8_t resp;     // 响应0x02（uint8）
        uint8_t status : 3; // 状态（uint3，0=成功）
        uint8_t reserved0 : 5; // 预留位（5位）
        uint8_t reserved1; // 预留（uint8）
        uint8_t reserved2; // 预留（uint8）
    } bits;  // 总位数：8+8+8+8+8+8=48位（6字节）
} UN_EHA_IdResetResp;
#pragma pack(pop)

// 电机ID设置指令（6字节）,???????????????????????
typedef struct {
    uint8_t magic[2];         // 0xFF,0xFF（2字节）
    uint8_t cmd;              // 0x84（1字节）
    uint16_t new_id;          // 新ID（uint11，0-7FF，2字节）
    uint8_t reserved;         // 预留（1字节，总6字节）
} EHA_IdSetCmd;

// 电机ID设置指令联合体（6字节，协议位域）
#pragma pack(push, 1)
typedef union {
    uint8_t data[6];  // 6字节CAN数据

    struct {
        uint8_t old_id_high; // 
        uint8_t old_id_low; // 
        uint8_t magic0;   // 固定0xFF（uint8）
        uint8_t magic1;   // 固定0xFF（uint8）
        uint8_t new_id_high;
        uint8_t new_id_low;
    } bits;  // 总位数：8+8+8+16+8=48位（6字节）
} UN_EHA_IdSetCmd;
#pragma pack(pop)

// 电机ID设置反馈（4字节，成功/失败均4字节）
typedef struct {
    uint8_t magic[2];         // 0xFF,0xFF（2字节）
    uint8_t resp;             // 0x03=成功，其他=失败（1字节）
    uint8_t new_id;           // 确认ID（低8位，1字节）
} EHA_IdSetResp;


// 电机ID设置反馈联合体（4字节，协议位域）
#pragma pack(push, 1)
typedef union {
    uint8_t data[4];  // 4字节CAN数据

    struct {
        uint8_t new_id_high;  // 确认ID（低8位，uint8）
        uint8_t new_id_low; // 确认ID（低8位，uint8）
        uint8_t magic;  
        uint8_t resp;    // 响应0x04=成功（uint8）
    } bits;  // 总位数 ：8*4=32位（4字节）
} UN_EHA_IdSetResp;
#pragma pack(pop)

// 电机刹车急停指令（3字节）
typedef struct {
    uint8_t motor_mode;       // 固定0x03（uint3，1字节）
    uint8_t brake_mode;       // 刹车模式（uint3，0-7，1字节）
    uint8_t reserved0;
    uint8_t force_level;      // 刹车力等级（uint8，0-255，1字节）
} EHA_BrakeCmd;

// 电机刹车指令联合体（3字节，协议位域）
#pragma pack(push, 1)
typedef union {
    uint8_t data[3];  // 3字节CAN数据

    struct {
        uint8_t motor_mode : 3; // 固定0x03（uint3）
        uint8_t brake_mode : 3; // 刹车模式（uint3，0-7）
        uint8_t reserved0 : 2;  // 预留位（2位）
        uint16_t force_level;    // 刹车力等级（uint8，0-255）??????????
    } bits;  // 总位数：8+8+8=24位（3字节）
} UN_EHA_BrakeCmd;
#pragma pack(pop)




class EHA_Motor
{

public:
    EHA_Motor(int socketcan_fd, int joint_id);
    ~EHA_Motor();
    EHA_JointControlCmd *phy_cmd_;
    float position_cmd_;   // 位置指令 mm

private:
    int socketcan_fd_;
    int joint_id_;
    EHA_MotorMode mode_;
    bool is_enable_;
    
    EHA_JointFeedback *gp_eha_fb;

    uint16_t eha_kp_to_proto(float kp_phy);       // 物理值转uint12
    uint16_t eha_kd_to_proto(float kd_phy);       // 物理值转uint9
    uint16_t eha_pos_to_proto(float pos_phy_mm);  // 物理值转uint12
    uint16_t eha_spd_to_proto(float spd_phy_mms); // 物理值转uint12
    uint16_t eha_ff_to_proto(float ff_phy_N);     // 物理值转uint16
    int send_control(int socketcan_fd, uint16_t joint_id, const EHA_JointControlCmd *phy, struct can_frame *recvout);
    int send_control_cmd(const UN_EHA_JointControlCmd *cmd, struct can_frame *frameout);

    int eha_parse_feedback_frame(const struct can_frame *frame, EHA_JointFeedback *fb);
    
    // 打印解析的反馈帧
    void print_parse_feedback_frame(const EHA_JointFeedback *feedback);
     // 查询ID
    int eha_query_motor_id(int socketcan_fd);
    // 重置ID
    int eha_reset_motor_id(int socketcan_fd);
    // 发送刹车指令（使用联合体）
    int eha_send_brake_cmd(const UN_EHA_BrakeCmd *cmd);

public:
    /* pvt control */
    int eha_set_pvt_cmd(const EHA_JointControlCmd *phy);           /* pvt control */
    int eha_set_position(float pos_phy_mm);                       /* position control */
    int eha_set_disable();                                        /* disable motor */
    int eha_set_enable();                                        /* enable motor */ 
    bool eha_is_fault(){return gp_eha_fb->error_code != 0;};   /* 电机是否故障 */

    /* set cmd with saved cmd */
    int eha_set_pvt_cmd();           /* pvt control */
    int eha_set_position();                       /* position control */

    bool eha_is_enable(){return is_enable_;};   /* 电机是否使能 */
        
    int get_joint_id() { return joint_id_; } 
    EHA_MotorMode eha_get_mode() {return mode_;}
    int eha_set_mode(EHA_MotorMode mode);
    int get_socketcan_fd() { return socketcan_fd_; }
    float eha_get_position(){return gp_eha_fb->pos_phy_mm;};
    float eha_get_velocity(){return gp_eha_fb->spd_phy_mms;};
    float eha_get_force(){return gp_eha_fb->force_phy_N;};
    float eha_get_motor_temp(){return gp_eha_fb->motor_mode;};
    float eha_get_mos_temp(){return gp_eha_fb->mos_temp;};
    int eha_get_error_code(){return gp_eha_fb->error_code;};

    void set_feadback_data(float pos_phy_mm, float spd_phy_mms, float force_phy_N, float motor_temp, float mos_temp, int error_code);

    // 设置机器人关节ID
    int eha_set_motor_id(int socketcan_fd, uint16_t old_id, uint16_t new_id);
    // 发送刹车指令，提供物理值。for user
    int eha_send_brake(const EHA_BrakeCmd *phy);


};  // end of EHA_Motor class


class EHA_Control
{

public:
    EHA_Control(int socketcan_fd);
    ~EHA_Control();
    void add_motor(int joint_id);
    std::unordered_map<int, std::shared_ptr<EHA_Motor>> motors;   /* 电机ID-电机对象映射 */
    int socketcan_fd_;
    std::vector<int> query_id();
    
    std::shared_ptr<EHA_Motor> get_motor(int joint_id){return motors[joint_id];};

    /* receive thread setting */
    float received_frequency_ = 500.0;  /* 接收线程运行频率，单位：Hz */
    int thread_priority_ = 93;
    std::atomic<bool> terminate_receiver_thread_ = false;
    bool receiver_thread_running_ = false;
    pthread_t receiver_thread_id_{};

    void canframeCallback(const can_frame& frame);

    bool startReceiverThread(int thread_priority);
    void start_receiver_thread(){receiver_thread_running_ = true;}
    void stop_receiver_thread(){receiver_thread_running_ = false;}
    static void* eha_receiver_thread(void* argv);
    mutable std::mutex mutex_;
    
};  // end of EHA_Control class


};  // end of eha namespace
#endif // EHA_CAN_HPP
