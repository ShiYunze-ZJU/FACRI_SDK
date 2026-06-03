#ifndef EMA_PROTOCOL_HPP
#define EMA_PROTOCOL_HPP

#include <cstdint>
#include <linux/can.h>
#include <stdio.h>
#include <iostream>
#include <thread>
#include <unordered_map>
#include <memory>
#include <mutex>
#include <atomic> 

#define EXT_FRAME_FLAG (1 << 31) /* 扩展帧标志处理 */

////// 模组通讯协议设计-V1.2(EMA) //////

namespace EMA
{

    enum EMA_MotorMode
    {
        EMA_MODE_PVT = 0x00,      // PVT 控制模式
        EMA_MODE_POSITION = 0x01, // 位置闭环模式
        EMA_MODE_VELOCITY = 0x02, // 速度模式
        EMA_MODE_BRAKE = 0x03,    // 电流、力矩、刹车控制: 电流（0）、转矩（1）、变阻尼制动（2）、能耗制动（3）、再生制动（4）
        EMA_MODE_QUERY = 0x07     // 控制参数查询
    };

    //////////////////////////// 1.1.1 ID设置指令(6字节)  /////////////////////////
    typedef struct
    {
        uint8_t magic[2]; // 0xFF,0xFF（2字节）
        uint8_t cmd;      // 0x00（1字节）
        uint16_t new_id;  // 新ID（uint11，0-7FF，2字节）
        uint8_t reserved; // 预留（1字节，总6字节）
    } EMA_IdSetCmd;

// 电机ID设置指令联合体（6字节，协议位域）
#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[6]; // 6字节CAN数据

        struct
        {
            uint8_t old_id_high; // 旧电机ID高8位
            uint8_t old_id_low;  // 旧电机ID低8位
            uint8_t magic0;      // 固定0x00（uint8）
            uint8_t magic1;      // 固定0x04（uint8）
            uint8_t new_id_high; // 新电机ID高8位
            uint8_t new_id_low;  // 新电机ID低8位
        } bits;                  // 总位数：8+8+8+8+8+8=6*8=48位（6字节）
    } UN_EMA_IdSetCmd;
#pragma pack(pop)

    // 电机ID设置反馈（4字节，成功/失败均4字节）
    typedef struct
    {
        uint8_t magic[2]; //
        uint8_t resp;     // 0x03=成功，其他=失败（1字节）
        uint8_t new_id;   // 确认ID（低8位，1字节）
    } EMA_IdSetResp;

// 电机ID设置反馈联合体（4字节，协议位域）
#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[4]; // 4字节CAN数据

        struct
        {
            uint8_t new_id_high; // 确认ID（高8位，uint8）
            uint8_t new_id_low;  // 确认ID（低8位，uint8）
            uint8_t magic;       // 0x01
            uint8_t resp;        // 响应0x03=成功（uint8），0x00=失败
        } bits;                  // 总位数 ：8*4=32位（4字节）
    } UN_EMA_IdSetResp;
#pragma pack(pop)

    //////////////////////////   1.1.2 查询CAN通讯ID   /////////////////////////////////
    // 电机ID查询指令（4字节）
    typedef struct
    {
        uint8_t magic[2]; // 0xFF,0xFF（2字节）
        uint8_t cmd;      // 0x82（1字节）
        uint8_t reserved; // 预留（1字节，总4字节）
    } EMA_IdQueryCmd;

// 电机ID查询指令联合体（4字节，协议位域）
#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[4]; // 4字节CAN数据

        struct
        {
            uint8_t magic0;   // 固定0xFF（uint8）
            uint8_t magic1;   // 固定0xFF（uint8）
            uint8_t cmd;      // 指令0x00（uint8）
            uint8_t reserved; // 预留（uint8）,0x82
        } bits;               // 总位数：8*4=32位（4字节）
    } UN_EMA_IdQueryCmd;
#pragma pack(pop)

    // 电机ID查询反馈（4字节）
    typedef struct
    {
        uint8_t magic[2]; // 0xFF,0xFF（2字节）
        uint8_t resp;     // 0x01（1字节）
        uint8_t motor_id; // 电机ID（uint8，0-255，1字节）
    } EMA_IdQueryResp;

// 电机ID查询反馈联合体（5字节，协议位域）
#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[5]; // 5字节CAN数据

        struct
        {
            uint8_t magic0;    // 成功:固定0xFF, 失败:0x80（uint8）
            uint8_t magic1;    // 成功:固定0xFF，失败:0x80（uint8）
            uint8_t resp;      // 响应0x01（uint8）
            uint16_t motor_id; // 成功:电机ID（uint8）,失败:0x8000
        } bits;                // 总位数：8*5=40位（5字节）
    } UN_EMA_IdQueryResp;
#pragma pack(pop)

    ////////////////////////////////  1.1.3电机零点设置指令  ///////////////////////////

    // 电机零点设置指令（4字节）
    typedef struct
    {
        uint8_t magic[2]; // 0xFF,0xFF（2字节）
        uint8_t cmd;      // 0x82（1字节）
        uint8_t reserved; // 预留（1字节，总4字节）
    } EMA_ZeroPointSetCmd;

// 电机零点设置指令联合体（4字节，协议位域）
#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[4]; // 4字节CAN数据

        struct
        {
            uint8_t id_high;  // 电机ID高8位（uint8）
            uint8_t id_low;   // 电机ID低8位（uint8）
            uint8_t cmd;      // 指令0x00（uint8）
            uint8_t reserved; // 预留（uint8）,固定:0x03
        } bits;               // 总位数：8*4=32位（4字节）
    } UN_EMA_ZeroPointSetCmd;
#pragma pack(pop)

    // 电机零点设置反馈（4字节，成功/失败均4字节）
    typedef struct
    {
        uint8_t magic[2]; //
        uint8_t resp;     // 0x03=成功，其他=失败（1字节）
        uint8_t new_id;   // 确认ID（低8位，1字节）
    } EMA_ZeroPointSetResp;

// 电机ID设置反馈联合体（4字节，协议位域）
#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[4]; // 4字节CAN数据

        struct
        {
            uint8_t id_high; // 确认ID（高8位，uint8）
            uint8_t id_low;  // 确认ID（低8位，uint8）
            uint8_t magic;   // 0x01
            uint8_t resp;    // 响应0x03=成功（uint8），0x00=失败
        } bits;              // 总位数 ：8*4=32位（4字节）
    } UN_EMA_ZeroPointSetResp;
#pragma pack(pop)

    ////////////////////////////  1.1.4电机心跳数据设置指令  ///////////////////////////

    // 电机心跳数据使能（4字节）
    typedef struct
    {
        uint8_t magic[2]; // 0xFF,0xFF（2字节）
        uint8_t cmd;      //
        uint8_t reserved; // 预留（1字节，总4字节）
    } EMA_HeartBeatdataEnableCmd;

// 电机心跳数据使能联合体（4字节，协议位域）
#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[4]; // 4字节CAN数据

        struct
        {
            uint8_t id_high;  // 电机ID高8位（uint8）
            uint8_t id_low;   // 电机ID低8位（uint8）
            uint8_t cmd;      // 发送指令0x00（uint8）
            uint8_t reserved; // 心跳数据使能指令固定:0x05
        } bits;               // 总位数：8*4=32位（4字节）
    } UN_EMA_HeartBeatdataEnableCmd;
#pragma pack(pop)

    // 电机心跳数据使能反馈（4字节，成功/失败均4字节）
    typedef struct
    {
        uint8_t magic[2]; //
        uint8_t resp;     // 0x05=成功，其他=失败（1字节）
        uint8_t id;       // 确认ID（低8位，1字节）
    } EMA_HeartBeatdataEnableResp;

// 电机心跳数据使能反馈联合体（4字节，协议位域）
#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[4]; // 4字节CAN数据

        struct
        {
            uint8_t id_high; // 确认ID（高8位，uint8）
            uint8_t id_low;  // 确认ID（低8位，uint8）
            uint8_t magic;   // 表示电机报文固定:0x01
            uint8_t resp;    // 响应0x05=成功（uint8），0x00=失败
        } bits;              // 总位数 ：8*4=32位（4字节）
    } UN_EMA_HeartBeatdataEnableResp;
#pragma pack(pop)

    // 电机心跳数据禁止（4字节）
    typedef struct
    {
        uint8_t magic[2]; // 0xFF,0xFF（2字节）
        uint8_t cmd;      //
        uint8_t reserved; // 预留（1字节，总4字节）
    } EMA_HeartBeatdataDisableCmd;

// 电机心跳数据禁止联合体（4字节，协议位域）
#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[4]; // 4字节CAN数据

        struct
        {
            uint8_t id_high;  // 电机ID高8位（uint8）
            uint8_t id_low;   // 电机ID低8位（uint8）
            uint8_t cmd;      // 发送指令0x00（uint8）
            uint8_t reserved; // 心跳数据禁止指令固定:0x06
        } bits;               // 总位数：8*4=32位（4字节）
    } UN_EMA_HeartBeatdataDisableCmd;
#pragma pack(pop)

    // 电机心跳数据禁止反馈（4字节，成功/失败均4字节）
    typedef struct
    {
        uint8_t magic[2]; //
        uint8_t resp;     // 0x05=成功，其他=失败（1字节）
        uint8_t id;       // 确认ID（低8位，1字节）
    } EMA_HeartBeatdataDisableResp;

// 电机心跳数据禁止反馈联合体（4字节，协议位域）
#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[4]; // 4字节CAN数据

        struct
        {
            uint8_t id_high; // 确认ID（高8位，uint8）
            uint8_t id_low;  // 确认ID（低8位，uint8）
            uint8_t magic;   // 表示电机报文固定:0x01
            uint8_t resp;    // 响应0x06=成功（uint8），0x00=失败
        } bits;              // 总位数 ：8*4=32位（4字节）
    } UN_EMA_HeartBeatdataDisableResp;
#pragma pack(pop)

    ////////////////////////////////// 1.1.5电机控制参数查询指令 ///////////////////////
    // 电机控制参数查询项枚举（uint8，0-9）
    enum EMA_MotorCtrCheckCode
    {
        EMA_CHECK_RESERVED = 0x00,  // 0x00,保留
        EMA_CHECK_POSITION = 0x01,  // 查询当前位置
        EMA_CHECK_RATE = 0x02,      // 查询当前速度
        EMA_CHECK_CURRENT = 0x03,   // 查询当前电流
        EMA_CHECK_POWER = 0x04,     // 查询当前功率
        EMA_CHECK_VOLTAGE = 0x05,   // 查询当前电压
        EMA_CHECK_MOTO_TEMP = 0x06, // 查询当前电机温度
        EMA_CHECK_DRIVE_TEMP = 0x07 // 查询当前驱动器温度
    };

    // 电机控制参数查询指令
    typedef struct
    {
        uint8_t motor_mode; // 固定为0x07,uint3
        uint8_t reserved;   // 保留数据
        uint8_t checkcode;  // 查询代码0-9,uint8
    } EMA_CtrArgCheckCmd;

#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[2]; // 整体2字节数据（用于CAN帧发送）（2字节，严格按位数定义）

        struct
        {
            uint8_t reserved : 5;   // 保留数据（uint5，0x0）保留数据是低5位
            uint8_t motor_mode : 3; // 电机模式（uint3，0x7）电机模式是高三位
            uint8_t checkcode : 8;  // 查询代码（uint8，对应0-9）
        } bits;                     // 位域拆分（总位数3+5+8=16位=2字节）
    } UN_EMA_CtrArgCheckCmd;
#pragma pack(pop)

    // 电机控制参数查询反馈指令
    typedef struct
    {
        uint8_t motor_mode; // 固定为0x07,uint3
        uint8_t reserved;   // 保留数据
        uint8_t respcode;   // 反馈代码0-9,uint8
        uint16_t respdata;  // 反馈数据0-65535
    } EMA_CtrArgCheckResp;

#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[4]; // 整体4字节数据（用于CAN帧发送）

        struct
        {
            uint32_t motor_mode : 3; // 电机模式（uint3，0x7）
            uint32_t reserved : 5;   // 保留数据（uint5，0x0）
            uint32_t respcode : 8;   // 查询代码（uint8，对应0-9）
            uint32_t respdata : 16;  // 反馈数据 (uint16, 0-65535)
        } bits;                      // 位域拆分（总位数3+5+8+16=32位=4字节）
    } UN_EMA_CtrArgCheckResp;
#pragma pack(pop)

    // 1.2电机控制指令

    // 力位混合模式指令（8字节，严格按位数定义）
    typedef struct
    {
        uint8_t motor_mode;  // uint3（0-7）
        float kp_phy;        // 物理值，对应0.0f-0.4095f）
        float kd_phy;        // 物理值，对应0.0f-0.511f）
        float pos_phy_du;    // 物理值，对应-180度-180度
        float spd_phy_rpm;   // 物理值，对应0rpm-409.5rpm
        float torque_phy_nm; // 物理值，对应-409.5Nm-409.5Nm
    } EMA_ForcePositionHybridCmd;

    /*
    #pragma pack(push, 1)
    typedef union  {
        uint8_t data[8];  // 整体8字节数据（用于CAN帧发送）

        struct {
            uint32_t torque_desired_proto : 12;   // 期望扭矩（uint12，0-4095，对应-409.5Nm-409.5Nm）
            uint32_t motor_mode : 3;    // uint3（0-7）
            uint32_t kp : 12;           // 参数KP（uint12，0-4095，对应0.0f-409.5f）
            uint32_t kd : 9;            // 参数KD（uint9，0-511，对应0.0f-5.11f）
            uint32_t pos_desired_proto : 16;  // 期望位置（uint16，0-65535，对应-180度-180度）
            uint32_t spd_desired_proto : 12;  // 期望速度（uint12，0-4095，对应0rpm-409.5rpm）

        } bits;  // 位域拆分（总位数3+12+9+16+12+12=28+36位=64位=8字节）
    }UN_EMA_ForcePositionHybridCmd;
    #pragma pack(pop)
    */

#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[8]; // 整体8字节数据（用于CAN帧发送）
        uint64_t forcepositionhybrid_proto;
    } UN_EMA_ForcePositionHybridCmd;
#pragma pack(pop)

    /////////////////////////////  1.2.2位置控制模式指令 ///////////////////////////////
    // 位置反馈参数（8字节，严格按位数定义）
    typedef struct
    {
        uint8_t motor_mode;        // uint3（0-7，协议规定反馈默认0x01）
        uint8_t reserved;          // 预留，0
        uint8_t packet_status;     // 报文状态，0-1
        float pos_desired_du;      // 物理值，对应协议float32（-180度~180度）
        float spd_desired_rpm;     // 物理值，对应协议uint12（0.0~409.5rpm）
        float current_threshold_a; // 物理值，对应协议uint12（0~40.95A）
    } EMA_PositionControlCmd;

// 位置反馈参数联合体（8字节，协议位域）

/*
#pragma pack(push, 1)
typedef union {
    uint8_t data[8];  // 8字节CAN数据
    struct {
        uint16_t current_threshold_proto : 12;    // 电流阈值（uint12）
        uint16_t spd_desired_proto : 12;          // 期望速度（uint12）
        uint32_t pos_desired_proto : 32;          // 期望位置（float32）
        uint8_t packet_status : 2;                // 报文状态（uint2，0-1）
        uint8_t reserved : 3;              // 预留（uint3，0）
        uint8_t motor_mode : 3;            // 电机模式（uint3）
    } bits;  // 总位数：3+3+2+32+12+12=64位（8字节）
} UN_EMA_PositionControlCmd;
#pragma pack(pop)
*/
#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[8]; // 8字节CAN数据
        uint64_t positioncontrol_proto;
    } UN_EMA_PositionControlCmd;
#pragma pack(pop)

    /////////////////////////////  1.2.3速度控制模式指令 ///////////////////////////////
    // 速度关节反馈参数（8字节，严格按位数定义）
    typedef struct
    {
        uint8_t motor_mode;        // uint3（0-7，协议规定反馈默认0x01）
        uint8_t reserved;          // 预留，0
        uint8_t packet_status;     // 报文状态，0-1
        float spd_desired_rpm;     // 物理值，对应协议uint12（-327.68rpm~327.68rpm）
        float current_threshold_a; // 物理值，对应协议uint16（0~65.536A）
    } EMA_SpeedControlCmd;

    /*
    // 速度关节反馈参数联合体（7字节，协议位域）
    #pragma pack(push, 1)
    typedef union {
        uint8_t data[7];  // 7字节CAN数据

        struct {
            uint8_t motor_mode : 3;            // 电机模式（uint3）
            uint8_t reserved : 3;              // 预留（uint3，0）
            uint8_t packet_status : 2;                // 报文状态（uint2，0-1）
            uint32_t spd_desired_proto : 32;          // 期望速度（float32）
            uint16_t current_threshold_proto : 16;    // 电流阈值（uint16）
        } bits;  // 总位数：3+3+2+32+16=56位（7字节）
    } UN_EMA_SpeedControlCmd;
    #pragma pack(pop)
    */

#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[7]; // 7字节CAN数据
    } UN_EMA_SpeedControlCmd;
#pragma pack(pop)

    /////////////////////////////  1.2.4电流、转矩控制模式和刹车控制指令 ///////////////////////////////

    enum EMA_CONTROL_STATUS
    {
        EMA_CTRL_CURRENT = 0x0,      // 电流控制
        EMA_CTRL_TORQUE = 0x1,       // 力矩控制
        EMA_CTRL_DAMPING_ = 0x2,     // 变阻尼制动
        EMA_CTRL_ENERGY_BRAKE = 0x3, // 能耗制动
        EMA_CTRL_REGEN_BRAKE = 0x4   // 再生制动
    };

    // 电流、转矩控制模式和刹车控制指令（3字节，严格按位数定义）
    typedef struct
    {
        uint8_t motor_mode;           // uint3（协议规定反馈默认0x03）
        uint8_t control_status;       // 控制状态，0-7
        uint8_t packet_status;        // 报文返回状态uint2,0-1
        float current_torque_desired; // 物理值，-327.68A~327.68A 或 -327.68Nm~327.68Nm
    } EMA_CurrentTorqueControlCmd;

// 电流、转矩控制模式和刹车控制指令联合体（3字节，协议位域）
/*
#pragma pack(push, 1)
typedef union {
    uint8_t data[3];  // 3字节CAN数据

    struct {
        uint32_t motor_mode : 3;            // 电机模式（uint3,固定0x03）
        uint32_t control_status : 3;            // 控制状态（uint3，0-7）
        uint32_t packet_status : 2;           // 报文返回状态（uint2，0-1）
        uint32_t current_torque_desired : 16;       // 期望电流/转矩（uint16，-32768~32768）
    } bits;  // 总位数：3+3+2+16=24位（3字节）
} UN_EMA_CurrentTorqueControlCmd;
#pragma pack(pop)
*/
#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[3]; // 3字节CAN数据
    } UN_EMA_CurrentTorqueControlCmd;
#pragma pack(pop)

    /////////////////////////////  1.3问答模式反馈报文 ///////////////////////////////
    // 问答模式反馈报文（8字节，严格按位数定义）
    typedef struct
    {
        uint8_t motor_mode;           // uint3（协议规定反馈默认0x03）
        uint8_t error_code;           // 错误信息，0~7
        float pos_phy_du;             // 物理值，位置数值范围，0-65535,对应-720~720度
        float spd_phy_rpm;            // 物理值，速度数值范围，0-4095,对应-512rpm~512rpm
        float current_phy_a;          // 物理值，电流数值范围，0-4095,对应0A-256A
        float motor_temp_phy_degree;  // 物理值，电机温度，uint8, 0-255对应-55~200度
        float driver_temp_phy_degree; // 物理值，驱动器温度，uint8,0-255对应-55~200度
    } EMA_AskAnswerFeedback;

// 问答模式反馈报文联合体（8字节，协议位域）
#pragma pack(push, 1)
    typedef union
    {
        uint8_t data[8]; // 8字节CAN数据

        struct
        {
            uint32_t motor_mode : 3;        // 电机模式（uint3,固定0x03）
            uint32_t error_code : 5;        // 错误信息（uint5，0-7）
            uint32_t pos_proto : 16;        // 位置数值范围，uint16,0-65535,对应-720~720度
            uint32_t spd_proto : 12;        // 速度数值范围，uint12,0-4095,对应-512rpm~512rpm
            uint32_t current_proto : 12;    // 电流数值范围，uint12,0-4095,对应0A-256A
            uint32_t motor_temp_proto : 8;  // 电机温度，uint8, 0-255对应-55~200度
            uint32_t driver_temp_proto : 8; // 驱动器温度,uint8,0-255对应-55~200度
        } bits;                             // 总位数：3+5+16+12+12+8+8=64位（8字节）
    } UN_EMA_AskAnswerFeedback;
#pragma pack(pop)

    //////////////////////////////////////  end //////////////////////////////////////

    class EMA_Motor
    {

    public:
        EMA_Motor(int socketcan_fd, int motor_id);
        ~EMA_Motor();
        int ema_get_joint_id();
        bool ema_is_enable() { return true; }; /* 电机是否使能 */
        bool ema_is_fault() { return false; }; /* 电机是否故障 */
        void ema_set_mode(int mode) { control_mode_ = mode; }
        int ema_set_pvt(const EMA_ForcePositionHybridCmd *phy);
        int ema_set_position(float pos_phy_du, float vel_rpm);
        int ema_set_velocity(float spd_phy_rpm);
        int ema_set_torque(float torque_phy_Nm);
        /* 没有输入的指令设置，保持当前值仍然给电机发送指令 */
        int ema_set_pvt();
        int ema_set_position();
        int ema_set_velocity();
        int ema_set_torque();

        void set_feadback_data(float pos, float vel, float torque, float motor_temp, float driver_temp, int error_code);

        float ema_get_position() { return pos_phy_; };
        float ema_get_velocity() { return velocity_; };
        float ema_get_torque() { return torque_phy_Nm_; };
        float ema_get_motor_temp() { return motor_temp_degree_; };
        float ema_get_driver_temp() { return driver_temp_degree_; };
        float ema_get_voltage() { return voltage_v_; };
        float ema_get_current() { return current_a_; };
        float ema_get_power() { return power_w_; };

        int ema_get_mode() { return control_mode_; };

        EMA_ForcePositionHybridCmd *phy_cmd_;  // save cmd from user or algorithm

    private:
        int socketcan_fd_;
        int joint_id_;
        int control_mode_;

        int error_code;
        float pos_phy_;
        float velocity_;
        float torque_phy_Nm_;
        float motor_temp_degree_;
        float driver_temp_degree_;

        float voltage_v_;
        float current_a_;
        float power_w_;

        // 物理值转uint12
        uint16_t ema_kp_to_proto(float kp_phy);
        // 物理值转uint9
        uint16_t ema_kd_to_proto(float kd_phy);
        // 物理值转uint16
        uint16_t ema_pos_to_proto(float pos_phy);
        // 物理值转uint12
        uint16_t ema_spd_to_proto(float velocity);
        // 物理值转uint12
        uint16_t ema_torque_to_proto(float torque_phy_Nm);
        int ema_set_motor_id(int socketcan_fd, uint16_t old_id, uint16_t new_id);
        int ema_query_motor_id();
        int ema_set_motor_zeropoint();
        int ema_enable_motor_heartbeat_data();
        int ema_disable_motor_heartbeat_data();
        int ema_query_motor_argument(int socketcan_fd, uint16_t motor_id, uint8_t checkcode, float *value_phy);
        int ema_send_forceposition_hybrid_cmd(int socketcan_fd, uint16_t motor_id,
                                              const UN_EMA_ForcePositionHybridCmd *cmd);
        int ema_send_forceposition_hybrid(int socketcan_fd, uint16_t motor_id,
                                          const EMA_ForcePositionHybridCmd *phy);
        int ema_motor_position_control_cmd(int socketcan_fd, uint16_t motor_id, const UN_EMA_PositionControlCmd *cmd);
        int ema_motor_position_control(int socketcan_fd, uint16_t motor_id, const EMA_PositionControlCmd *phy);
        int ema_motor_speed_control_cmd(int socketcan_fd, uint16_t motor_id, const UN_EMA_SpeedControlCmd *cmd);
        int ema_motor_speed_control(int socketcan_fd, uint16_t motor_id, const EMA_SpeedControlCmd *phy);
        int ema_motor_current_torque_Control_cmd(int socketcan_fd, uint16_t motor_id, const UN_EMA_CurrentTorqueControlCmd *cmd);
        int ema_motor_current_torque_Control(int socketcan_fd, uint16_t motor_id, const EMA_CurrentTorqueControlCmd *phy);
        int ema_parse_askanswer_feedback_frame(const struct can_frame *frame, EMA_AskAnswerFeedback *fb);
    };

    class EMA_Control
    {
    public:
        EMA_Control(int socketcan_fd);
        ~EMA_Control();
        void add_motor(int joint_id);


        std::unordered_map<int, std::shared_ptr<EMA_Motor>> motors; /* 电机ID-电机对象映射 */

        std::shared_ptr<EMA_Motor> get_motor(int joint_id){return motors[joint_id];};
        int socketcan_fd_;
        /* receive thread setting */
        float received_frequency_ = 500.0; /* 接收线程运行频率，单位：Hz */
        int thread_priority_ = 93;
        std::atomic<bool> terminate_receiver_thread_ = false;
        bool receiver_thread_running_ = false;
        pthread_t receiver_thread_id_{};
        void canframeCallback(const can_frame &frame);
        bool startReceiverThread(int thread_priority);
        void start_receiver_thread(){receiver_thread_running_ = true;}
        void stop_receiver_thread(){receiver_thread_running_ = false;}
        static void *ema_receiver_thread(void *argv);
        mutable std::mutex mutex_;
    };

}
#endif // EMA_CAN_HPP
