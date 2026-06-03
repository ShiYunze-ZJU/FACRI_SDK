#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>
#include <time.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <cstdint>
#include <iostream>
#include <thread> 
#include <vector>
#include <algorithm>
#include "EHA/EHA_protocol.hpp"
#include "LOG/log.hpp"



namespace EHA
{

EHA_Motor::EHA_Motor(int socketcan_fd, int joint_id)
    : socketcan_fd_(socketcan_fd), joint_id_(joint_id)
{
    gp_eha_fb = new EHA_JointFeedback();
    phy_cmd_ = new EHA_JointControlCmd();

    mode_ = EHA_MODE_STANDBY;
}
EHA_Motor::~EHA_Motor()
{
    delete gp_eha_fb;
    delete phy_cmd_;
}
// KP转换（物理值→uint12（0-4095））
uint16_t EHA_Motor::eha_kp_to_proto(float kp_phy)
{
    const float MIN_KP = 0.0f;
    const float MAX_KP = 5000.0f; // 假设物理范围0-500，映射到0-4095, KP, KP值得范围从0到500改为0到5000.2025年11月26日
    if (kp_phy <= MIN_KP)
        return 0;
    if (kp_phy >= MAX_KP)
        return 4095;
    return (uint16_t)((kp_phy - MIN_KP) * 4095.0f / (MAX_KP - MIN_KP));
}

// KD转换（物理值→uint9（0-511））
uint16_t EHA_Motor::eha_kd_to_proto(float kd_phy)
{
    const float MIN_KD = 0.0f;
    const float MAX_KD = 50.0f; // 假设物理范围0-50，映射到0-511
    if (kd_phy <= MIN_KD)
        return 0;
    if (kd_phy >= MAX_KD)
        return 511;
    return (uint16_t)((kd_phy - MIN_KD) * 511.0f / (MAX_KD - MIN_KD));
}

// 位置转换（物理值→uint12（0-4095））
uint16_t EHA_Motor::eha_pos_to_proto(float pos_phy_mm)
{
    const float MIN_POS = -35.0f;
    const float MAX_POS = 35.0f; // 物理范围-35~35mm，映射到0-4095
    if (pos_phy_mm < MIN_POS)
        return 0;
    if (pos_phy_mm > MAX_POS)
        return 4095;
    return (uint16_t)(((pos_phy_mm - MIN_POS) / (MAX_POS - MIN_POS)) * 4095.0f);
}

// 速度转换（物理值→uint12（0-4095））
uint16_t EHA_Motor::eha_spd_to_proto(float spd_phy_mms)
{
    const float MIN_SPD = -600.0f;
    const float MAX_SPD = 600.0f; // 物理范围-600~600mm/s，映射到0-4095
    if (spd_phy_mms < MIN_SPD)
        return 0;
    if (spd_phy_mms > MAX_SPD)
        return 4095;
    return (uint16_t)(((spd_phy_mms - MIN_SPD) / (MAX_SPD - MIN_SPD)) * 4095.0f);
}

// 前馈力转换（物理值→uint16（0-65535））
uint16_t EHA_Motor::eha_ff_to_proto(float ff_phy_N)
{
    const float MIN_FF = -14000.0f;
    const float MAX_FF = 14000.0f; // 物理范围-14000~14000N，映射到0-65535
    if (ff_phy_N < MIN_FF)
        return 0;
    if (ff_phy_N > MAX_FF)
        return 65535;
    return (uint16_t)(((ff_phy_N - MIN_FF) / (MAX_FF - MIN_FF)) * 65535.0f);
}

/**
 * @brief 设置关节的位置指令
 *
 * @param socketcan_fd CAN socket文件描述符
 * @param joint_id 关节ID（0x01-0x7FF）
 * @param pos_phy_mm 目标位置（单位：mm）
 * @return int 0成功，-1失败，-2发送失败
 */
int EHA_Motor::eha_set_position(float pos_phy_mm)
{
    struct can_frame send_frame;
    this->position_cmd_ = pos_phy_mm;
    memset(&send_frame, 0, sizeof(send_frame));
    send_frame.can_id = joint_id_;
    send_frame.can_dlc = 8;
    if (joint_id_ < 0x01 || joint_id_ >= 0x7FF)
    {
        LOG_ERROR("Arguement is EROR.\n");
        return -1;
    }
    if(mode_ != EHA_MODE_POSITION)
    {
        return -1;
    }
    else
    {
        /* 清空结构体，确保所有位为0 */
        uint8_t motor_mode = EHA_MODE_POSITION;
        // 添加的预案
        send_frame.data[0] |= (motor_mode & 0x7) << 5;
        uint16_t kd_proto = eha_kd_to_proto(0.0);
        send_frame.data[1] |= (kd_proto >> 8) & 0x1; // kd的最高位，第9位放在data[1]的最低位
        send_frame.data[2] |= kd_proto & 0xff;       // kd的低8位放在data[2]

        uint16_t pos_proto = eha_pos_to_proto(pos_phy_mm);
        send_frame.data[3] |= (pos_proto >> 4) & 0xff; // 位置的高8位放在data[3]
        send_frame.data[4] |= (pos_proto & 0xf) << 4;  // 位置的低4位放在data[4]的高4位

        uint16_t spd_proto = eha_spd_to_proto(0.0);
        send_frame.data[4] |= (spd_proto >> 8) & 0xf; // 速度的高4位放在data[4]的低4位
        send_frame.data[5] |= spd_proto & 0xff;       // 速度的低8位放在data[5] 

        uint16_t feedforward_proto = eha_ff_to_proto(0.0);
        send_frame.data[6] = (feedforward_proto >> 8) & 0xff; // 前馈力共16位，高8位放在data[6]
        send_frame.data[7] = feedforward_proto & 0xff;        // 前馈力共16位，低8位放在data[7]

        /* 解析完结构体，发送联合体 */
        if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -2;
        }
        return 0;
    }
    
}


int EHA_Motor::eha_set_mode(EHA_MotorMode mode)
{
    
    struct can_frame send_frame;
    memset(&send_frame, 0, sizeof(send_frame));
    send_frame.can_id = joint_id_;
    send_frame.can_dlc = 8;

    mode_ = mode;

    send_frame.data[0] |= (mode & 0x7) << 5;
    uint16_t kp_proto = eha_kp_to_proto(0.0);
    send_frame.data[0] |= (kp_proto >> 7) & 0x1f; // kp的高5位放在字节的低5位
    send_frame.data[1] |= (kp_proto & 0x7f) << 1; // kp的低7位放在字节的高7位

    uint16_t kd_proto = eha_kd_to_proto(0.0);
    send_frame.data[1] |= (kd_proto >> 8) & 0x1; // kd的最高位，第9位放在data[1]的最低位
    send_frame.data[2] |= kd_proto & 0xff;       // kd的低8位放在data[2]

    uint16_t pos_proto = eha_pos_to_proto(0.0);
    send_frame.data[3] |= (pos_proto >> 4) & 0xff; // 位置的高8位放在data[3]
    send_frame.data[4] |= (pos_proto & 0xf) << 4;  // 位置的低4位放在data[4]的高4位

    uint16_t spd_proto = eha_spd_to_proto(0.0);
    send_frame.data[4] |= (spd_proto >> 8) & 0xf; // 速度的高4位放在data[4]的低4位
    send_frame.data[5] |= spd_proto & 0xff;       // 速度的低8位放在data[5] 

    uint16_t feedforward_proto = eha_ff_to_proto(0.0);

    send_frame.data[6] = (feedforward_proto >> 8) & 0xff; // 前馈力共16位，高8位放在data[6]
    send_frame.data[7] = feedforward_proto & 0xff;        // 前馈力共16位，低8位放在data[7]
    send_frame.data[0] |= (mode_ & 0x7) << 5;


    /* 解析完结构体，发送联合体 */
    if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        return -2;
    }
    return 1;
}

/**
 * @brief 设置关节的使能指令
 *
 * @param socketcan_fd_ CAN套接字文件描述符
 * @param joint_id_ 关节ID（0x01-0x7FF）
 * @return int 成功返回0，失败返回复数错误码
 */
int EHA_Motor::eha_set_enable()
{

    is_enable_ = false;
    struct can_frame send_frame;
    memset(&send_frame, 0, sizeof(send_frame));
    send_frame.can_id = joint_id_;
    send_frame.can_dlc = 8;
    if (joint_id_ < 0x01 || joint_id_ >= 0x7FF)
    {
        LOG_ERROR("Arguement is EROR.\n");
        return -1;
    }
    mode_ = EHA_MODE_ENABLE;
    // 添加的预案
    send_frame.data[0] |= (EHA_MODE_TORQUE & 0x7) << 5;
    uint16_t kp_proto = eha_kp_to_proto(0.0);
    send_frame.data[0] |= (kp_proto >> 7) & 0x1f; // kp的高5位放在字节的低5位
    send_frame.data[1] |= (kp_proto & 0x7f) << 1; // kp的低7位放在字节的高7位

    uint16_t kd_proto = eha_kd_to_proto(0.0);
    send_frame.data[1] |= (kd_proto >> 8) & 0x1; // kd的最高位，第9位放在data[1]的最低位
    send_frame.data[2] |= kd_proto & 0xff;       // kd的低8位放在data[2]

    uint16_t pos_proto = eha_pos_to_proto(0.0);
    send_frame.data[3] |= (pos_proto >> 4) & 0xff; // 位置的高8位放在data[3]
    send_frame.data[4] |= (pos_proto & 0xf) << 4;  // 位置的低4位放在data[4]的高4位

    uint16_t spd_proto = eha_spd_to_proto(0.0);
    send_frame.data[4] |= (spd_proto >> 8) & 0xf; // 速度的高4位放在data[4]的低4位
    send_frame.data[5] |= spd_proto & 0xff;       // 速度的低8位放在data[5] 

    uint16_t feedforward_proto = eha_ff_to_proto(0.0);

    send_frame.data[6] = (feedforward_proto >> 8) & 0xff; // 前馈力共16位，高8位放在data[6]
    send_frame.data[7] = feedforward_proto & 0xff;        // 前馈力共16位，低8位放在data[7]

    /* 解析完结构体，发送联合体 */
    if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        return -1;
    }
    is_enable_ = true;
    return 1;
}

/**
 * @brief 设置关节的失能指令
 *
 * @param socketcan_fd_ CAN套接字文件描述符
 * @param joint_id_ 关节ID（0x01-0x7FF）
 * @return int 成功返回0，失败返回复数错误码
 */
int EHA_Motor::eha_set_disable()
{
    struct can_frame send_frame;
    memset(&send_frame, 0, sizeof(send_frame));
    send_frame.can_id = joint_id_;
    send_frame.can_dlc = 8;
    if (joint_id_ < 0x01 || joint_id_ >= 0x7FF)
    {
        LOG_ERROR("Arguement is EROR.\n");
        return -1;
    }
    mode_ = EHA_MODE_DISABLE;
    uint8_t motor_mode = 0x0;  /* 给电机模式赋值，失能模式赋值为0x00 */
    send_frame.data[0] |= (motor_mode & 0x7) << 5;

    /* 解析完结构体，发送联合体 */
    if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        return -2;
    }
    is_enable_ = false; 
    return 0;
}


/**
 * @brief 设置关节的PVT控制指令
 *
 * @param socketcan_fd_ CAN套接字文件描述符
 * @param joint_id_ 关节ID（0x01-0x7FF）
 * @param phy 指向EHA_JointControlCmd结构体的指针，包含控制指令
 * @return int 成功返回0，失败返回复数错误码
 */
int EHA_Motor::eha_set_pvt_cmd(const EHA_JointControlCmd *phy)
{

    struct can_frame send_frame;
    /* 存下来 当前的指令 ， 后续需要用 */
    phy_cmd_->kp_phy = phy->kp_phy;
    phy_cmd_->kd_phy = phy->kd_phy;
    phy_cmd_->pos_phy_mm = phy->pos_phy_mm;
    phy_cmd_->spd_phy_mms = phy->spd_phy_mms;
    phy_cmd_->feedforward_phy_N = phy->feedforward_phy_N;


    memset(&send_frame, 0, sizeof(send_frame));
    send_frame.can_id = joint_id_;
    send_frame.can_dlc = 8;
    if (!phy || joint_id_ < 0x01 || joint_id_ >= 0x7FF)
    {
        LOG_ERROR("Arguement is EROR.\n");
        return -1;
    }
    if(mode_ != EHA_MODE_TORQUE)
    {
        LOG_ERROR("Motor mode is not TORQUE.\n");
        return -1;
    }
    else
    {
        uint8_t motor_mode = mode_;

        send_frame.data[0] |= (motor_mode & 0x7) << 5;

        uint16_t kp_proto = eha_kp_to_proto(phy->kp_phy);
        send_frame.data[0] |= (kp_proto >> 7) & 0x1f; // kp的高5位放在字节的低5位
        send_frame.data[1] |= (kp_proto & 0x7f) << 1; // kp的低7位放在字节的高7位

        uint16_t kd_proto = eha_kd_to_proto(phy->kd_phy);
        send_frame.data[1] |= (kd_proto >> 8) & 0x1; // kd的最高位，第9位放在data[1]的最低位
        send_frame.data[2] |= kd_proto & 0xff;       // kd的低8位放在data[2]

        uint16_t pos_proto = eha_pos_to_proto(phy->pos_phy_mm);
        send_frame.data[3] |= (pos_proto >> 4) & 0xff; // 位置的高8位放在data[3]
        send_frame.data[4] |= (pos_proto & 0xf) << 4;  // 位置的低4位放在data[4]的高4位

        uint16_t spd_proto = eha_spd_to_proto(phy->spd_phy_mms);
        send_frame.data[4] |= (spd_proto >> 8) & 0xf; // 速度的高4位放在data[4]的低4位
        send_frame.data[5] |= spd_proto & 0xff;       // 速度的低8位放在data[5] 

        uint16_t feedforward_proto = eha_ff_to_proto(phy->feedforward_phy_N);

        send_frame.data[6] = (feedforward_proto >> 8) & 0xff; // 前馈力共16位，高8位放在data[6]
        send_frame.data[7] = feedforward_proto & 0xff;        // 前馈力共16位，低8位放在data[7]

        /* 解析完结构体，发送联合体 */
        if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -2;
        }
        return 0;
    }
}


/**
 * @brief 设置关节的位置指令
 * @return int 0成功，-1失败，-2发送失败
 */
int EHA_Motor::eha_set_position()
{
    struct can_frame send_frame;
    memset(&send_frame, 0, sizeof(send_frame));
    send_frame.can_id = joint_id_;
    send_frame.can_dlc = 8;
    if (joint_id_ < 0x01 || joint_id_ >= 0x7FF)
    {
        LOG_ERROR("Arguement is EROR.\n");
        return -1;
    }
    if(mode_ != EHA_MODE_POSITION)
    {
        LOG_ERROR("Motor mode is not POSITION.\n");
        return -1;
    }
    else
    {
         /* 清空结构体，确保所有位为0 */
        uint8_t motor_mode = mode_;
        // 添加的预案
        send_frame.data[0] |= (motor_mode & 0x7) << 5;
        uint16_t kd_proto = eha_kd_to_proto(0.0);
        send_frame.data[1] |= (kd_proto >> 8) & 0x1; // kd的最高位，第9位放在data[1]的最低位
        send_frame.data[2] |= kd_proto & 0xff;       // kd的低8位放在data[2]

        uint16_t pos_proto = eha_pos_to_proto(position_cmd_);
        send_frame.data[3] |= (pos_proto >> 4) & 0xff; // 位置的高8位放在data[3]
        send_frame.data[4] |= (pos_proto & 0xf) << 4;  // 位置的低4位放在data[4]的高4位

        uint16_t spd_proto = eha_spd_to_proto(0.0);
        send_frame.data[4] |= (spd_proto >> 8) & 0xf; // 速度的高4位放在data[4]的低4位
        send_frame.data[5] |= spd_proto & 0xff;       // 速度的低8位放在data[5] 

        uint16_t feedforward_proto = eha_ff_to_proto(0.0);
        send_frame.data[6] = (feedforward_proto >> 8) & 0xff; // 前馈力共16位，高8位放在data[6]
        send_frame.data[7] = feedforward_proto & 0xff;        // 前馈力共16位，低8位放在data[7]

        /* 解析完结构体，发送联合体 */
        if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -2;
        }
        return 0;
    }
   
}


/**
 * @brief 设置关节的PVT控制指令
 *
 * @param socketcan_fd_ CAN套接字文件描述符
 * @param joint_id_ 关节ID（0x01-0x7FF）
 * @return int 成功返回0，失败返回复数错误码
 */
int EHA_Motor::eha_set_pvt_cmd()
{
    struct can_frame send_frame;
    memset(&send_frame, 0, sizeof(send_frame));
    send_frame.can_id = joint_id_;
    send_frame.can_dlc = 8;
    if (!phy_cmd_ || joint_id_ < 0x01 || joint_id_ >= 0x7FF)
    {
        LOG_ERROR("Arguement is EROR.\n");
        return -1;
    }
    if(mode_ != EHA_MODE_TORQUE)
    {
        LOG_ERROR("Motor mode is not TORQUE.\n");
        return -1;
    }
    else
    {
        
        uint8_t motor_mode = mode_;

        send_frame.data[0] |= (motor_mode & 0x7) << 5;

        uint16_t kp_proto = eha_kp_to_proto(phy_cmd_->kp_phy);
        send_frame.data[0] |= (kp_proto >> 7) & 0x1f; // kp的高5位放在字节的低5位
        send_frame.data[1] |= (kp_proto & 0x7f) << 1; // kp的低7位放在字节的高7位

        uint16_t kd_proto = eha_kd_to_proto(phy_cmd_->kd_phy);
        send_frame.data[1] |= (kd_proto >> 8) & 0x1; // kd的最高位，第9位放在data[1]的最低位
        send_frame.data[2] |= kd_proto & 0xff;       // kd的低8位放在data[2]

        uint16_t pos_proto = eha_pos_to_proto(phy_cmd_->pos_phy_mm);
        send_frame.data[3] |= (pos_proto >> 4) & 0xff; // 位置的高8位放在data[3]
        send_frame.data[4] |= (pos_proto & 0xf) << 4;  // 位置的低4位放在data[4]的高4位

        uint16_t spd_proto = eha_spd_to_proto(phy_cmd_->spd_phy_mms);
        send_frame.data[4] |= (spd_proto >> 8) & 0xf; // 速度的高4位放在data[4]的低4位
        send_frame.data[5] |= spd_proto & 0xff;       // 速度的低8位放在data[5] 

        uint16_t feedforward_proto = eha_ff_to_proto(phy_cmd_->feedforward_phy_N);

        send_frame.data[6] = (feedforward_proto >> 8) & 0xff; // 前馈力共16位，高8位放在data[6]
        send_frame.data[7] = feedforward_proto & 0xff;        // 前馈力共16位，低8位放在data[7]

        /* 解析完结构体，发送联合体 */
        if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -2;
        }
        return 0;
    }
}


int EHA_Motor::send_control_cmd(const UN_EHA_JointControlCmd *cmd, struct can_frame *frameout)
{
    if (!cmd || joint_id_ < 0x01 || joint_id_ >= 0x7FF)
    {
        return -1;
    }

    struct can_frame send_frame, recv_frame;
    memset(&send_frame, 0, sizeof(send_frame));
    send_frame.can_id = joint_id_;
    send_frame.can_dlc = 8;
    memcpy(send_frame.data, cmd->data, 8); // 直接使用联合体数据

    // fprintf(stderr, "**********************************\n");
    // fprintf(stderr, "can frame data: ");
    // for (int i = 0; i < 8; i++) {
    // 	fprintf(stderr, "%#04x ", send_frame.data[i]);
    // }
    // fprintf(stderr, "\n\n");

    if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        return -2;
    }

    // fprintf(stderr, "write send_frame OK.\n");

    struct timespec times = {0, 500000}; // delay 500um
    nanosleep(&times, NULL);

    int ret = read(socketcan_fd_, &recv_frame, sizeof(recv_frame));
    if (ret < 0)
    {
        perror("read can device");
        return -3;
    }
    else if (ret < (int)sizeof(recv_frame))
    {
        fprintf(stderr, "Uncompletely read can frame.\n");
        return -4;
    }

    memcpy(frameout, &recv_frame, sizeof(recv_frame));

    return 0;
}

// 机器人关节控制， for user
int EHA_Motor::send_control(int socketcan_fd, uint16_t joint_id, const EHA_JointControlCmd *phy, struct can_frame *recvout)
{
    if (!phy || joint_id < 0x01 || joint_id >= 0x7FF)
    {
        LOG_ERROR("Arguement is EROR.\n");
        return -1;
    }

    UN_EHA_JointControlCmd cmd;
    memset(&cmd, 0, sizeof(cmd));

    // 添加的预案
    cmd.data[0] |= (phy->motor_mode & 0x7) << 5;

    uint16_t kp_proto = eha_kp_to_proto(phy->kp_phy);
    cmd.data[0] |= (kp_proto >> 7) & 0x1f; // kp的高5位放在字节的低5位
    cmd.data[1] |= (kp_proto & 0x7f) << 1; // kp的低7位放在字节的高7位

    uint16_t kd_proto = eha_kd_to_proto(phy->kd_phy);
    cmd.data[1] |= (kd_proto >> 8) & 0x1; // kd的最高位，第9位放在data[1]的最低位
    cmd.data[2] |= kd_proto & 0xff;       // kd的低8位放在data[2]

    uint16_t pos_proto = eha_pos_to_proto(phy->pos_phy_mm);
    cmd.data[3] |= (pos_proto >> 4) & 0xff; // 位置的高8位放在data[3]
    cmd.data[4] |= (pos_proto & 0xf) << 4;  // 位置的低4位放在data[4]的高4位

    uint16_t spd_proto = eha_spd_to_proto(phy->spd_phy_mms);
    cmd.data[4] |= (spd_proto >> 8) & 0xf; // 速度的高4位放在data[4]的低4位
    cmd.data[5] |= spd_proto & 0xff;       // 速度的低8位放在data[5]

    uint16_t feedforward_proto = eha_ff_to_proto(phy->feedforward_phy_N);
    cmd.data[6] = (feedforward_proto >> 8) & 0xff; // 前馈力共16位，高8位放在data[6]
    cmd.data[7] = feedforward_proto & 0xff;        // 前馈力共16位，低8位放在data[7]

    return send_control_cmd(&cmd, recvout);
}

// 解析反馈帧（使用联合体）
int EHA_Motor::eha_parse_feedback_frame(const struct can_frame *frame, EHA_JointFeedback *fb)
{
    if (!frame || !fb || frame->can_dlc != 8)
    {
        return -1;
    }

    UN_EHA_JointFeedback fb_un;
    memcpy(fb_un.data, frame->data, 8); // 用联合体解析

    int motor_mode = (fb_un.data[0] >> 5) & 0x7;
    fb->motor_mode = motor_mode;

    int error_code = fb_un.data[0] & 0x1f;
    fb->error_code = error_code;

    // 协议值转物理值, 因原始联合体及位域的定义有问题，2025年11月26日修改如下

    int pos_mm = (fb_un.data[1] << 4) | ((fb_un.data[2] >> 4) & 0xf);
    fb->pos_phy_mm = (pos_mm * 70.0f / 4095.0f) - 35.0f;

    int spd_mm = ((fb_un.data[2] & 0xf) << 8) | fb_un.data[3];
    fb->spd_phy_mms = (spd_mm * 1200.0f / 4095.0f) - 600.0f;

    int force_n = (fb_un.data[4] << 8) | fb_un.data[5];
    fb->force_phy_N = (force_n * 28000.0f / 65535.0f) - 14000.0f;

    fb->motor_temp = (fb_un.data[6] - 50.0f) / 2.0f;
    fb->mos_temp = (fb_un.data[7] - 50.0f) / 2.0f;

    return 0;
}

void EHA_Motor::print_parse_feedback_frame(const EHA_JointFeedback *feedback)
{
    printf("motor_mode : %u\n", feedback->motor_mode);
    printf("error_code : %u\n", feedback->error_code);
    printf("pos: %.2f\n", feedback->pos_phy_mm);
    printf("spd: %.2f\n", feedback->spd_phy_mms);
    printf("force: %.2f\n", feedback->force_phy_N);
    printf("motor temp: %u\n", feedback->motor_temp);
    printf("mos_temp: %u\n", feedback->mos_temp);
}
// 电机ID查询（使用联合体）
int EHA_Motor::eha_query_motor_id(int socketcan_fd)
{
    int motor_id = 0;
    struct can_frame send_frame, recv_frame;
    UN_EHA_IdQueryCmd cmd_un;
    UN_EHA_IdQueryResp resp_un;

    cmd_un.bits.magic0 = 0xFF;
    cmd_un.bits.magic1 = 0xFF;
    cmd_un.bits.cmd = 0x00;
    cmd_un.bits.reserved = 0x82;

    send_frame.can_id = 0x7FF; // 帧ID
    send_frame.can_dlc = 4;    // 数据长度char总数，data long  of char
    memcpy(send_frame.data, cmd_un.data, 4);

    // fprintf(stderr, "**********************************\n");
    // fprintf(stderr, "can frame data: ");
    // for (int i = 0; i < 4; i++) {
    // 	fprintf(stderr, "%#04x ", send_frame.data[i]);
    // }
    // fprintf(stderr, "\n\n");

    int ret = write(socketcan_fd, &send_frame, sizeof(send_frame));
    if (ret < 0)
    {
        LOG_ERROR("write can0 send_frame error.\n");
        return -2;
    }
    else if (ret < (int)sizeof(send_frame))
    {
        LOG_ERROR("Uncompletely write.\n");
        return -3;
    }

    fprintf(stderr, "write send_frame OK.\n");

    // struct timeval timeout = {1, 0};
    // setsockopt(socketcan_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

    struct timespec times = {0, 500000}; // delay 500us
    nanosleep(&times, NULL);

    // motor id solve
    ssize_t nbytes = read(socketcan_fd, &recv_frame, sizeof(recv_frame));
    if (nbytes < 0)
    {
        perror("read fail");
        return -3;
    }
    else if (nbytes < (ssize_t)sizeof(recv_frame))
    {
        perror("Incomplete CAN frame");
        return -4;
    }
    if (recv_frame.can_id != 0x7FF || recv_frame.can_dlc != 5)
    {
        return -5;
    }
    fprintf(stderr, "can ID: %#x, can_dlc:%d\n", recv_frame.data[4], recv_frame.can_dlc);
    memcpy(resp_un.data, recv_frame.data, 5);
    if (resp_un.bits.magic0 == 0xFF && resp_un.bits.magic1 == 0xFF && resp_un.bits.resp == 0x01)
    {
        motor_id = recv_frame.data[4];
        return motor_id;
    }

    return -6;
}

// 电机ID重置（使用联合体）
int EHA_Motor::eha_reset_motor_id(int socketcan_fd)
{
    struct can_frame send_frame, recv_frame;
    UN_EHA_IdResetCmd cmd_un;
    cmd_un.bits.magic0 = 0x7F;
    cmd_un.bits.magic1 = 0x7F;
    cmd_un.bits.cmd = 0x00;
    cmd_un.bits.reserved0 = 0x05;
    cmd_un.bits.reserved1 = 0x7F;
    cmd_un.bits.reserved2 = 0x7F;

    send_frame.can_id = 0x7FF;
    send_frame.can_dlc = 6;
    memcpy(send_frame.data, cmd_un.data, 6);

    // fprintf(stderr, "**********************************\n");
    // fprintf(stderr, "can frame data: ");
    // for (int i = 0; i < 6; i++) {
    // 	fprintf(stderr, "%#04x ", send_frame.data[i]);
    // }
    // fprintf(stderr, "\n\n");

    if (write(socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        LOG_ERROR("write can0 send_frame error.\n");
        return -1;
    }

    struct timespec times = {0, 500000}; // delay 500us
    nanosleep(&times, NULL);

    // struct timeval timeout = {1, 0};
    // setsockopt(socketcan_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    ssize_t nbytes = read(socketcan_fd, &recv_frame, sizeof(recv_frame));
    if (nbytes < 0)
    {
        perror("read fail");
        return -2;
    }
    else if (nbytes < (ssize_t)sizeof(recv_frame))
    {
        perror("Incomplete CAN frame");
        return -3;
    }
    LOG_INFO("In %s: read can0 %ldBytes OK!\n", __func__, sizeof(recv_frame));

    if (recv_frame.can_id != 0x7FF || recv_frame.can_dlc != 6)
    {
        return -4;
    }

    UN_EHA_IdResetResp resp_un;
    memcpy(resp_un.data, recv_frame.data, 6);
    return (resp_un.bits.magic0 == 0x7F && resp_un.bits.magic1 == 0x7F &&
            resp_un.bits.resp == 0x01)
                ? 0
                : -5;
}

// 电机ID设置（使用联合体）
int EHA_Motor::eha_set_motor_id(int socketcan_fd, uint16_t old_id, uint16_t new_id)
{
    if (new_id < 0x01 || new_id >= 0x7FF || old_id < 0x1 || old_id >= 0x7FF)
    {
        return -1;
    }

    struct can_frame send_frame, recv_frame;
    UN_EHA_IdSetCmd cmd_un;
    cmd_un.bits.magic0 = 0x00;
    cmd_un.bits.magic1 = 0x04;
    cmd_un.bits.old_id_high = 0x00;
    cmd_un.bits.old_id_low = old_id;
    cmd_un.bits.new_id_high = 0x00;
    cmd_un.bits.new_id_low = new_id;

    send_frame.can_id = 0x7FF;
    send_frame.can_dlc = 6;
    memcpy(send_frame.data, cmd_un.data, 6);

    LOG_INFO("Will Set ID %u into %u ...\n", old_id, new_id);
    if (write(socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        LOG_ERROR("write can0 send_frame error.\n");
        return -2;
    }

    struct timespec times = {0, 500000}; // delay 500us
    nanosleep(&times, NULL);

    // struct timeval timeout = {1, 0};
    // setsockopt(socketcan_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    ssize_t nbytes = read(socketcan_fd, &recv_frame, sizeof(recv_frame));

    if (nbytes < 0)
    {
        perror("read fail");
        return -3;
    }
    else if (nbytes < (ssize_t)sizeof(recv_frame))
    {
        perror("Incomplete CAN frame");
        return -4;
    }

    if (recv_frame.can_id != 0x7FF || recv_frame.can_dlc != 4)
    {
        return -5;
    }

    UN_EHA_IdSetResp resp_un;
    memcpy(resp_un.data, recv_frame.data, 4);

    LOG_INFO("resp_un.bits.resp = %#x\n", resp_un.bits.resp);

    return resp_un.bits.resp == 0x04 ? 0 : -6;
}

// 发送刹车指令（使用联合体）
int EHA_Motor::eha_send_brake_cmd(const UN_EHA_BrakeCmd *cmd)
{
    if (!cmd || joint_id_ < 0x01 || joint_id_ >= 0x7FF)
    {
        return -1;
    }

    struct can_frame frame;
    memset(&frame, 0, sizeof(frame));
    frame.can_id = joint_id_;
    frame.can_dlc = 3;
    memcpy(frame.data, cmd->data, 3);

    if (write(socketcan_fd_, &frame, sizeof(frame)) != sizeof(frame))
    {
        LOG_ERROR("write can0 send_frame error.\n");
        return -2;
    }

    // struct timespec times = {0, 500000}; // delay 500us
    // nanosleep(&times, NULL);

    // read(socketcan_fd_, &recv_frame, sizeof(recv_frame));

    return 0;
}

// 发送刹车指令，for user
int EHA_Motor::eha_send_brake(const EHA_BrakeCmd *phy)
{
    if (!phy || joint_id_ < 0x01 || joint_id_ >= 0x7FF)
    {
        LOG_ERROR("Arguement is EROR.\n");
        return -1;
    }

    UN_EHA_BrakeCmd cmd;
    memset(&cmd, 0, sizeof(cmd));

    cmd.bits.motor_mode = phy->motor_mode;
    cmd.bits.brake_mode = phy->brake_mode;
    cmd.bits.reserved0 = phy->reserved0;

    const float MIN_FF = -14000.0f;
    const float MAX_FF = 14000.0f; // 物理范围-14000~14000N，映射到-32768-32767
    if (phy->force_level < MIN_FF)
    {
        cmd.bits.force_level = -32768;
    }
    else if (phy->force_level > MAX_FF)
    {
        cmd.bits.force_level = 32767;
    }
    else
    {
        cmd.bits.force_level = (uint16_t)((phy->force_level - MIN_FF) * 65535.0f / (MAX_FF - MIN_FF) - 32768.0f);
    }

    return eha_send_brake_cmd(&cmd);
}

void EHA_Motor::set_feadback_data(float pos_phy_mm, float spd_phy_mms, float force_phy_N, float motor_temp, float mos_temp, int error_code)
{
    gp_eha_fb->pos_phy_mm = pos_phy_mm;
    gp_eha_fb->spd_phy_mms = spd_phy_mms;
    gp_eha_fb->force_phy_N = force_phy_N;
    gp_eha_fb->motor_temp = motor_temp;
    gp_eha_fb->mos_temp = mos_temp;
    gp_eha_fb->error_code = error_code;
    // std::cout << "pos_phy_mm: " << pos_phy_mm << std::endl;
    // std::cout << "spd_phy_mms: " << spd_phy_mms << std::endl;
    // std::cout << "force_phy_N: " << force_phy_N << std::endl;
    // std::cout << "motor_temp: " << motor_temp << std::endl;
    // std::cout << "mos_temp: " << mos_temp << std::endl;
    // std::cout << "error_code: " << error_code << std::endl;
}


/*****************************************************************************************************************************/
/*****************************************************************************************************************************/
/*****************************************************************************************************************************/
/************************************** EHA Control class        *************************************************************/
/*****************************************************************************************************************************/
/*****************************************************************************************************************************/
/*****************************************************************************************************************************/

EHA_Control::EHA_Control(int socketcan_fd) : socketcan_fd_(socketcan_fd)
{
    // 初始化电机映射为空
    motors.clear();
    received_frequency_ = 500.0;
    startReceiverThread(thread_priority_);
}
EHA_Control::~EHA_Control()
{
    // 初始化电机映射为空
    terminate_receiver_thread_ = true;
    pthread_join(receiver_thread_id_, nullptr);
    if (socketcan_fd_ >= 0) 
    {  // 只有有效才关闭
        close(socketcan_fd_);
        socketcan_fd_ = -1;    // 关闭后立刻置为 -1，防止重复关闭
    }
    motors.clear();
    
}

void EHA_Control::add_motor(int joint_id)
{
    motors.emplace(joint_id, std::make_shared<EHA_Motor>(socketcan_fd_, joint_id));
}
bool EHA_Control::startReceiverThread(int thread_priority)
{
    // Frame reception is accomplished in a separate, event-driven thread.
    // See also: https://www.thegeekstuff.com/2012/04/create-threads-in-linux/
    // 标记为false，表示接收线程尚未被请求终止。  
    // 这个标志将在需要停止线程时被设置为true.
    terminate_receiver_thread_ = false;
    // 使用pthread_create函数创建一个新线程，该线程将执行socketcan_receiver_thread函数
    // receiver_thread_id_用于存储新创建的线程的标识符。
        // 第四个参数是传递给线程函数的参数，这里是当前SocketCAN类的实例指针（this）。  
    int rc = pthread_create(&receiver_thread_id_, nullptr, &EHA::EHA_Control::eha_receiver_thread, this);
    if (rc != 0)
    {
        std::cout << "[ERROR] Unable to start receiver thread" << std::endl;
        return false;
    }
    //ROS_INFO("Successfully started receiver thread with ID %lu", receiver_thread_id_);
    std::cout << "[INFO] Successfully started receiver thread with ID " << receiver_thread_id_ << std::endl;
    std::cout << "[INFO] Attempting to set thread priority to " << thread_priority << std::endl;

    sched_param sched{ .sched_priority = thread_priority };
    // 使用pthread_setschedparam函数设置接收线程的调度策略和优先级。
    // 第一个参数是线程的标识符。
    // 第二个参数是调度策略，这里使用SCHED_FIFO（先进先出调度策略）。
    // 第三个参数是指向sched_param结构体的指针，包含具体的调度参数。
    // 注意：设置线程的调度策略和优先级可能需要相应的权限（如root权限）。

    // 尝试设置实时调度策略（需要root权限）
    int ret = pthread_setschedparam(receiver_thread_id_, SCHED_FIFO, &sched);

    if (ret != 0)
    {
        // 没有root权限，设置会失败，改用普通调度策略
        std::cout << "[EHA] Failed to set real-time scheduling policy (SCHED_FIFO). " << std::endl;
        std::cout << "[EHA] This is normal when running without root privileges. " << std::endl;
        std::cout << "[EHA] Fallback to SCHED_OTHER (default scheduler)." << std::endl;

        // 使用SCHED_OTHER策略（非实时调度），优先级参数会被忽略
        sched_param default_sched{ .sched_priority = 0 };
        pthread_setschedparam(receiver_thread_id_, SCHED_OTHER, &default_sched);
    }
    else
    {
        std::cout << "[INFO] Successfully set real-time scheduling policy (SCHED_FIFO)" << std::endl;
    }

    return true;
}

void* EHA_Control::eha_receiver_thread(void* argv)
{
    /*
    * The first and only argument to this function
    * is the pointer to the object, which started the thread.
    */
    // std::this_thread::sleep_for(std::chrono::milliseconds(10));
    auto* this_ptr = (EHA_Control*)argv;

    can_frame rx_frame{};// 使用CAN帧结构体的默认构造函数进行初始化

    // Run until termination signal received
    this_ptr->receiver_thread_running_ = true;// 标记接收线程正在运行
    std::cout << "[INFO] Receiver thread started, sock_fd_: " << this_ptr->socketcan_fd_ << std::endl;

    // 循环运行，直到接收到终止信号
    while (!this_ptr->terminate_receiver_thread_ && this_ptr != nullptr)
    {
        if(!this_ptr->receiver_thread_running_)
        {
            // std::cout << "[ERROR] Receiver thread not started, wait for it to start" << std::endl;
            usleep(100000); // 等待100毫秒，确保接收线程被启动
            continue;
        }
        // 检查socket是否有效
        if (this_ptr->motors.empty()) 
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;  // 空了就等一下再检查
        }
        /* EHA 的限制，每次都要发送指令下位机才会响应 */
        for(auto m : this_ptr->motors)
        {
            auto start_time = std::chrono::steady_clock::now();
            if(m.second->eha_is_enable())
            {
                if(m.second->eha_get_mode() == EHA::EHA_MODE_POSITION)
                {
                    m.second->eha_set_position();
                }
                else if (m.second->eha_get_mode() == EHA::EHA_MODE_TORQUE)
                {
                    m.second->eha_set_pvt_cmd();
                }
            }
            // 获取缓冲区所有的数据，直到为空
            while(1)
            {
                int len = read(this_ptr->socketcan_fd_, &rx_frame, CAN_MTU);

                // std::cout << "[INFO] read len: " << len << std::endl;
                if (len != CAN_MTU)
                { 
                    break; // 退出循环
                }
                else
                {
                    // 成功读取数据
                    this_ptr->canframeCallback(rx_frame);
                }
            }
            /* 控制接收线程的运行频率 - 移除不必要的日志 */
            auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - start_time);
            auto target_cycle_ms = std::chrono::milliseconds(int(1000.0 / this_ptr->received_frequency_));
            auto sleep_time = target_cycle_ms - elapsed_ms;
            // std::cout << "[INFO] sleep_time: " << sleep_time.count() << " ms" << std::endl;
            if (sleep_time > std::chrono::milliseconds(0))
            {
                std::this_thread::sleep_for(sleep_time);
            }
        }  
    }
    // 标记接收线程已停止运行
    this_ptr->receiver_thread_running_ = false;
    // std::cout << "[INFO] Receiver thread stopped" << std::endl;
    return nullptr;
}


void EHA_Control::canframeCallback(const can_frame &frame)
{
    // 使用std::lock_guard自动管理mutex_的锁定和解锁，以确保线程安全
    // 当guard对象被创建时，它会自动锁定mutex_；当guard对象被销毁（例如，离开作用域时），它会自动解锁mutex_
	std::lock_guard<std::mutex> guard(mutex_);
    // 查找电机，如果没有找到则直接返回
    if (motors.find(frame.can_id) == motors.end()) 
    {
        return;
    }
    // 提取数据并转换为物理值
    const uint8_t *data = frame.data;
    int error_code = data[0] & 0x1f;

    // 协议值转物理值（原始联合体及位域定义有问题，2025年11月26日修改）
    int pos_mm = (data[1] << 4) | ((data[2] >> 4) & 0xf);
    float pos_phy_mm = (pos_mm * 70.0f / 4095.0f) - 35.0f;

    int spd_mm = ((data[2] & 0xf) << 8) | data[3];
    float spd_phy_mms = (spd_mm * 1200.0f / 4095.0f) - 600.0f;      
    // float spd_phy_mms = ((spd_mm * 28000.0f / 4095.0f) - 14000.0f) * 1000.0;     /* TBD  速度这个数表示实际的pvt计算出来的力指令，从EHA获取 */
    int force_n = (data[4] << 8) | data[5];
    float force_phy_N = (force_n * 28000.0f / 65535.0f) - 14000.0f;

    float motor_temp = (data[6] - 50.0f) / 2.0f;
    float mos_temp = (data[7] - 50.0f) / 2.0f;

    // 更新电机反馈数据
    motors[frame.can_id]->set_feadback_data(pos_phy_mm, spd_phy_mms, force_phy_N,
                            motor_temp, mos_temp, error_code);

}

std::vector<int> EHA_Control::query_id()
{
    std::vector<int> motor_ids;
    int socketcan_fd = socketcan_fd_;
    int motor_id = 0;
    struct can_frame send_frame, recv_frame;
    UN_EHA_IdQueryCmd cmd_un;
    UN_EHA_IdQueryResp resp_un;

    cmd_un.bits.magic0 = 0xFF;
    cmd_un.bits.magic1 = 0xFF;
    cmd_un.bits.cmd = 0x00;
    cmd_un.bits.reserved = 0x82;

    send_frame.can_id = 0x7FF; // 帧ID
    send_frame.can_dlc = 4;    // 数据长度char总数，data long  of char
    memcpy(send_frame.data, cmd_un.data, 4);

    
    // motor id solve
    for(int i = 0; i < 10; i++)   // 最多查询10个电机
    {
        int ret = write(socketcan_fd, &send_frame, sizeof(send_frame));
        if (ret < 0)
        {
            LOG_ERROR("write can0 send_frame error.\n");
            return motor_ids;
        }
        else if (ret < (int)sizeof(send_frame))
        {
            LOG_ERROR("Uncompletely write.\n");
            return motor_ids;
        }

        fprintf(stderr, "write send_frame OK.\n");

        // struct timeval timeout = {1, 0};
        // setsockopt(socketcan_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

        struct timespec times = {0, 500000}; // delay 500us
        nanosleep(&times, NULL);
        
        ssize_t nbytes = read(socketcan_fd, &recv_frame, sizeof(recv_frame));
        if (nbytes < 0)
        {
            perror("read fail");
            continue;
        }
        else if (nbytes < (ssize_t)sizeof(recv_frame))
        {
            perror("Incomplete CAN frame");
            continue;
        }
        if (recv_frame.can_id != 0x7FF || recv_frame.can_dlc != 5)
        {
            continue;
        }
        fprintf(stderr, "can ID: %#x, can_dlc:%d\n", recv_frame.data[4], recv_frame.can_dlc);
        memcpy(resp_un.data, recv_frame.data, 5);
        if (resp_un.bits.magic0 == 0xFF && resp_un.bits.magic1 == 0xFF && resp_un.bits.resp == 0x01)
        {
            motor_id = recv_frame.data[4];
            if(find(motor_ids.begin(), motor_ids.end(), motor_id) == motor_ids.end())
            {
                motor_ids.push_back(motor_id);
            }
        }
        usleep(100000); // delay 1s
    }
    return motor_ids;
}

}
