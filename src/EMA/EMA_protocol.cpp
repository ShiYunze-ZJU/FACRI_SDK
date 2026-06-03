#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <cstdint>
#include <time.h>

#include "EMA/EMA_protocol.hpp"
#include "LOG/log.hpp"

namespace EMA
{

    EMA_Motor::EMA_Motor(int socketcan_fd, int motor_id)
    {
        socketcan_fd_ = socketcan_fd;
        joint_id_ = motor_id;
        control_mode_ = EMA_MODE_PVT;
        this->phy_cmd_ = new EMA_ForcePositionHybridCmd();
    }

    EMA_Motor::~EMA_Motor()
    {
        close(socketcan_fd_);
    }

    // KP转换（物理值→uint12（0-4095））
    uint16_t EMA_Motor::ema_kp_to_proto(float kp_phy)
    {
        const float MIN_KP = 0.0f;
        const float MAX_KP = 409.5f; // 假设物理范围0-409.5，映射到0-4095
        if (kp_phy < MIN_KP)
            return 0;
        if (kp_phy > MAX_KP)
            return 4095;
        return (uint16_t)((kp_phy - MIN_KP) * 4095.0f / (MAX_KP - MIN_KP));
    }

    // KD转换（物理值→uint9（0-511））
    uint16_t EMA_Motor::ema_kd_to_proto(float kd_phy)
    {
        const float MIN_KD = 0.0f;
        const float MAX_KD = 51.1f; // 假设物理范围0-51.1，映射到0-511
        if (kd_phy < MIN_KD)
            return 0;
        if (kd_phy > MAX_KD)
            return 511;
        return (uint16_t)((kd_phy - MIN_KD) * 511.0f / (MAX_KD - MIN_KD));
    }

    // 位置转换（物理值→uint16（0-65535））
    uint16_t EMA_Motor::ema_pos_to_proto(float pos_phy_du)
    {
        const float MIN_POS = -3.14f;
        const float MAX_POS = 3.14f; // 物理范围-π~π，映射到(32768-31400)~(32768+31400)
        if (pos_phy_du < MIN_POS)
            return 32768 - 31400;
        if (pos_phy_du > MAX_POS)
            return 32768 + 31400;
        return (uint16_t)(((pos_phy_du - MIN_POS) / (MAX_POS - MIN_POS)) * 62800.0f) + 32768 - 31400;
    }

    // 速度转换（物理值→uint12（0-4095））
    uint16_t EMA_Motor::ema_spd_to_proto(float spd_phy_rpm)
    {
        const float MIN_SPD = -20.0f;
        const float MAX_SPD = 20.0f; // 物理范围-20 ~ 20 rpm，映射到0-4095

        if (spd_phy_rpm < MIN_SPD)
            return 0;
        if (spd_phy_rpm > MAX_SPD)
            return 4095;
        return (uint16_t)(((spd_phy_rpm - MIN_SPD) / (MAX_SPD - MIN_SPD)) * 4095.0f);
    }

    // 旋转力转换（物理值→uint12（0-4095））
    uint16_t EMA_Motor::ema_torque_to_proto(float torque_phy_Nm)
    {
        const float MIN_TORQUE = -204.8f;
        const float MAX_TORQUE = 204.7f; // 物理范围-204.8~204.7Nm，映射到0-4095

        if (torque_phy_Nm < MIN_TORQUE)
            return 0;
        if (torque_phy_Nm > MAX_TORQUE)
            return 4095;
        return (uint16_t)(((torque_phy_Nm - MIN_TORQUE) / (MAX_TORQUE - MIN_TORQUE)) * 4095.0f);
    }

    /***
     * @brief 设置电机位置和速度
     * @param pos_phy_du 位置物理值（单位：度）[-pi, pi]
     * @param vel_rpm 速度物理值（单位：rpm）[0, 409.5]
     * @return int 0：成功 -1：失败
     */
    int EMA_Motor::ema_set_position(float pos_phy_du, float vel_rpm)
    {
        this->phy_cmd_->pos_phy_du = pos_phy_du;
        this->phy_cmd_->spd_phy_rpm = vel_rpm;

        u_int8_t l_ctol_mode = EMA_MODE_POSITION, l_reserve = 0x0, l_packet_status = 0x0;

        float current_thread = 0.0f;
        struct can_frame send_frame;
        memset(&send_frame, 0, sizeof(send_frame));

        if (joint_id_ < 0x1 || joint_id_ >= 0x7FF)
        {
            return -1;
        }
        /* set can id and can dlc */
        unsigned int can_id = (0x04 << 8) | joint_id_ | EXT_FRAME_FLAG;
        send_frame.can_id = can_id;
        send_frame.can_dlc = 8; // 位置控制指令数据共8个字节
        // data[0]字节设置：电机模式uint3、预留uint3、报文状态uint2设置
        send_frame.data[0] |= (l_ctol_mode & 0x7) << 5; /* 控制模式 */
        send_frame.data[0] |= (l_reserve & 0x7) << 2;   /* 保留状态字 */
        send_frame.data[0] |= l_packet_status & 0x3;    /* 报文状态 */

        float f_pos_du = pos_phy_du;
        float POS_MIN = -3.14;
        float POS_MAX = 3.14;
        uint32_t proto_pos = 0;

        if (f_pos_du <= POS_MIN)
        {
            proto_pos = 32768 - 31400;
        }
        else if (f_pos_du >= POS_MAX)
        {
            proto_pos = 32768 + 31400;
        }
        else
        {
            proto_pos = ((((f_pos_du - POS_MIN) / (POS_MAX - POS_MIN)) * 62800.0f) + 32768 - 31400);
        }
        // 位置uint32_t的4个字节依次从高字节到低字节
        send_frame.data[1] = (proto_pos >> 24) & 0xff;
        send_frame.data[2] = (proto_pos >> 16) & 0xff;
        send_frame.data[3] = (proto_pos >> 8) & 0xff;
        send_frame.data[4] = proto_pos & 0xff;

        float f_spd_rpm = vel_rpm;
        float SPD_MIN = -20.0f;
        float SPD_MAX = 20.0f;
        uint16_t proto_spd;

        if (f_spd_rpm <= SPD_MIN)
        {
            proto_spd = 0;
        }
        else if (f_spd_rpm >= SPD_MAX)
        {
            proto_spd = 4095;
        }
        else
        {
            proto_spd = ((f_spd_rpm - SPD_MIN) / (SPD_MAX - SPD_MIN)) * 4095.0f;
        }
        // LOG_INFO("proto_spd = %#06x\n", proto_spd);

        // cmd.bits.spd_desired_proto = proto_spd;
        // 期望速度uint12设置
        send_frame.data[5] = (proto_spd >> 4) & 0xff;
        send_frame.data[6] |= (proto_spd & 0xf) << 4;

        float f_current_a = current_thread;
        float CURRENT_MIN = 0;
        float CURRENT_MAX = 40.95;
        uint16_t proto_current;

        if (f_current_a <= CURRENT_MIN)
        {
            proto_current = 0;
        }
        else if (f_spd_rpm >= SPD_MAX)
        {
            proto_current = 4095;
        }
        else
        {
            proto_current = ((f_current_a - CURRENT_MIN) / (CURRENT_MAX - CURRENT_MIN)) * 4095.0f;
        }
        // 电流阈值uint12设置
        send_frame.data[6] |= (proto_current >> 8) & 0xf;
        send_frame.data[7] = proto_current & 0xff;

        if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -1;
        }
        return 0;
    }
    /***
     * @brief 设置电机速度
     * @param spd_phy_rpm 速度物理值（单位：rpm）[0, 409.5]
     * @return int 0：成功 -1：失败
     */
    int EMA_Motor::ema_set_velocity(float spd_phy_rpm)
    {
        this->phy_cmd_->spd_phy_rpm = spd_phy_rpm;

        u_int8_t l_ctol_mode = EMA_MODE_VELOCITY, l_reserve = 0x0, l_packet_status = 0x0;
        float current_thread = 0.0f;
        struct can_frame send_frame;
        memset(&send_frame, 0, sizeof(send_frame));

        if (joint_id_ < 0x1 || joint_id_ >= 0x7FF)
        {
            return -1;
        }

        unsigned int can_id = (0x03 << 8) | joint_id_ | EXT_FRAME_FLAG;
        send_frame.can_id = can_id;
        send_frame.can_dlc = 7; // 速度控制模式指令数据共7个字节

        send_frame.data[0] |= (l_ctol_mode & 0x7) << 5;
        send_frame.data[0] |= (l_reserve & 0x7) << 2;
        send_frame.data[0] |= l_packet_status & 0x3;

        float f_spd_rpm = spd_phy_rpm;
        float SPD_MIN = -327.68f;
        float SPD_MAX = 327.68f;
        uint32_t proto_spd;

        if (f_spd_rpm <= SPD_MIN)
        {
            proto_spd = 0;
        }
        else if (f_spd_rpm >= SPD_MAX)
        {
            proto_spd = 65535;
        }
        else
        {
            proto_spd = ((f_spd_rpm - SPD_MIN) / (SPD_MAX - SPD_MIN)) * 65535.0f;
        }

        // cmd.bits.spd_desired_proto = proto_spd;
        // 设置期望速度uint32,由高字节到低字节,0x000083e7
        send_frame.data[1] = (proto_spd >> 24) & 0xff;
        send_frame.data[2] = (proto_spd >> 16) & 0xff;
        send_frame.data[3] = (proto_spd >> 8) & 0xff;
        send_frame.data[4] = proto_spd & 0xff;

        float f_current_a = current_thread;
        float CURRENT_MIN = 0;
        float CURRENT_MAX = 65.536;
        uint16_t proto_current;

        if (f_current_a <= CURRENT_MIN)
        {
            proto_current = 0;
        }
        else if (f_current_a >= SPD_MAX)
        {
            proto_current = 65535;
        }
        else
        {
            proto_current = ((f_current_a - CURRENT_MIN) / (CURRENT_MAX - CURRENT_MIN)) * 65535.0f;
        }

        // cmd.bits.current_threshold_proto = proto_current;
        // 设置电流阈值
        send_frame.data[5] = (proto_current >> 8) & 0xff;
        send_frame.data[6] = proto_current & 0xff;
        if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -1;
        }
        return 0;
    }
    /***
     * @brief 设置电机力位混合控制
     * @param phy 力位混合控制物理值
     * @return int 0：成功 -1：失败
     */
    int EMA_Motor::ema_set_pvt(const EMA_ForcePositionHybridCmd *phy)
    {
        this->phy_cmd_->pos_phy_du = phy->pos_phy_du;
        this->phy_cmd_->spd_phy_rpm = phy->spd_phy_rpm;
        this->phy_cmd_->kp_phy = phy->kp_phy;
        this->phy_cmd_->kd_phy = phy->kd_phy;

        struct can_frame send_frame;
        memset(&send_frame, 0, sizeof(send_frame));

        if (joint_id_ < 0x1 || joint_id_ >= 0x7FF)
        {
            return -1;
        }
        unsigned int can_id = (0x2E << 8) | joint_id_ | EXT_FRAME_FLAG; // 标识符为0x2E+ID

        send_frame.can_id = can_id;
        send_frame.can_dlc = 8;


         // kp set
        uint16_t kp_proto = ema_kp_to_proto(phy->kp_phy);
        // kd set
        uint16_t kd_proto = ema_kd_to_proto(phy->kd_phy);
        send_frame.data[0] = ((phy->motor_mode & 0x07) << 5) | ((kp_proto & 0xf80) >> 7);
        send_frame.data[1] = (kp_proto & 0x7f) << 1 | (kd_proto & 0x100) >> 8;
        send_frame.data[2] = kd_proto & 0xff;

        // pos set 依据手册pos不可能为0???????????????????????????????
        uint32_t pos_proto = ema_pos_to_proto(phy->pos_phy_du); // 0x8bb8
        send_frame.data[3] |= (pos_proto >> 8) & 0xff;
        send_frame.data[4] |= pos_proto & 0xff;

        // spd set
        uint16_t spd_proto = ema_spd_to_proto(phy->spd_phy_rpm);
        uint16_t torque_proto = ema_torque_to_proto(phy->torque_phy_nm);
        send_frame.data[5] = (spd_proto >> 4) & 0xff;
        send_frame.data[6] = (spd_proto & 0xf) << 4 | ((torque_proto & 0xf00) >> 8);
        send_frame.data[7] = torque_proto & 0xff;

        if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -1;
        }
        return 0;
    }
    /***
     * @brief 设置电机转矩
     * @param torque_phy_Nm 转矩物理值（单位：Nm）[-65.536, 65.536]
     * @return int 0：成功 -1：失败
     */
    int EMA_Motor::ema_set_torque(float torque_phy_Nm)
    {
        return 0;
    }


    /***
     * @brief 设置电机位置和速度
     * @param pos_phy_du 位置物理值（单位：度）[-pi, pi]
     * @param vel_rpm 速度物理值（单位：rpm）[0, 409.5]
     * @return int 0：成功 -1：失败
     */
    int EMA_Motor::ema_set_position()
    {

        u_int8_t l_ctol_mode = EMA_MODE_POSITION, l_reserve = 0x0, l_packet_status = 0x0;

        float current_thread = 0.0f;
        struct can_frame send_frame;
        memset(&send_frame, 0, sizeof(send_frame));

        if (joint_id_ < 0x1 || joint_id_ >= 0x7FF)
        {
            return -1;
        }
        /* set can id and can dlc */
        unsigned int can_id = (0x04 << 8) | joint_id_ | EXT_FRAME_FLAG;
        send_frame.can_id = can_id;
        send_frame.can_dlc = 8; // 位置控制指令数据共8个字节
        // data[0]字节设置：电机模式uint3、预留uint3、报文状态uint2设置
        send_frame.data[0] |= (l_ctol_mode & 0x7) << 5; /* 控制模式 */
        send_frame.data[0] |= (l_reserve & 0x7) << 2;   /* 保留状态字 */
        send_frame.data[0] |= l_packet_status & 0x3;    /* 报文状态 */

        float f_pos_du = phy_cmd_->pos_phy_du;
        float POS_MIN = -3.14;
        float POS_MAX = 3.14;
        uint32_t proto_pos = 0;

        if (f_pos_du <= POS_MIN)
        {
            proto_pos = 32768 - 31400;
        }
        else if (f_pos_du >= POS_MAX)
        {
            proto_pos = 32768 + 31400;
        }
        else
        {
            proto_pos = ((((f_pos_du - POS_MIN) / (POS_MAX - POS_MIN)) * 62800.0f) + 32768 - 31400);
        }
        // 位置uint32_t的4个字节依次从高字节到低字节
        send_frame.data[1] = (proto_pos >> 24) & 0xff;
        send_frame.data[2] = (proto_pos >> 16) & 0xff;
        send_frame.data[3] = (proto_pos >> 8) & 0xff;
        send_frame.data[4] = proto_pos & 0xff;

        float f_spd_rpm = phy_cmd_->spd_phy_rpm;
        float SPD_MIN = -20.0f;
        float SPD_MAX = 20.0f;
        uint16_t proto_spd;

        if (f_spd_rpm <= SPD_MIN)
        {
            proto_spd = 0;
        }
        else if (f_spd_rpm >= SPD_MAX)
        {
            proto_spd = 4095;
        }
        else
        {
            proto_spd = ((f_spd_rpm - SPD_MIN) / (SPD_MAX - SPD_MIN)) * 4095.0f;
        }
        // LOG_INFO("proto_spd = %#06x\n", proto_spd);

        // cmd.bits.spd_desired_proto = proto_spd;
        // 期望速度uint12设置
        send_frame.data[5] = (proto_spd >> 4) & 0xff;
        send_frame.data[6] |= (proto_spd & 0xf) << 4;

        float f_current_a = current_thread;
        float CURRENT_MIN = 0;
        float CURRENT_MAX = 40.95;
        uint16_t proto_current;

        if (f_current_a <= CURRENT_MIN)
        {
            proto_current = 0;
        }
        else if (f_spd_rpm >= SPD_MAX)
        {
            proto_current = 4095;
        }
        else
        {
            proto_current = ((f_current_a - CURRENT_MIN) / (CURRENT_MAX - CURRENT_MIN)) * 4095.0f;
        }
        // 电流阈值uint12设置
        send_frame.data[6] |= (proto_current >> 8) & 0xf;
        send_frame.data[7] = proto_current & 0xff;

        if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -1;
        }
        return 0;
    }
    /***
     * @brief 设置电机速度
     * @param spd_phy_rpm 速度物理值（单位：rpm）[0, 409.5]
     * @return int 0：成功 -1：失败
     */
    int EMA_Motor::ema_set_velocity()
    {
        u_int8_t l_ctol_mode = EMA_MODE_VELOCITY, l_reserve = 0x0, l_packet_status = 0x0;
        float current_thread = 0.0f;
        struct can_frame send_frame;
        memset(&send_frame, 0, sizeof(send_frame));

        if (joint_id_ < 0x1 || joint_id_ >= 0x7FF)
        {
            return -1;
        }

        unsigned int can_id = (0x03 << 8) | joint_id_ | EXT_FRAME_FLAG;
        send_frame.can_id = can_id;
        send_frame.can_dlc = 7; // 速度控制模式指令数据共7个字节

        send_frame.data[0] |= (l_ctol_mode & 0x7) << 5;
        send_frame.data[0] |= (l_reserve & 0x7) << 2;
        send_frame.data[0] |= l_packet_status & 0x3;

        float f_spd_rpm = phy_cmd_->spd_phy_rpm;
        float SPD_MIN = -327.68f;
        float SPD_MAX = 327.68f;
        uint32_t proto_spd;

        if (f_spd_rpm <= SPD_MIN)
        {
            proto_spd = 0;
        }
        else if (f_spd_rpm >= SPD_MAX)
        {
            proto_spd = 65535;
        }
        else
        {
            proto_spd = ((f_spd_rpm - SPD_MIN) / (SPD_MAX - SPD_MIN)) * 65535.0f;
        }

        // cmd.bits.spd_desired_proto = proto_spd;
        // 设置期望速度uint32,由高字节到低字节,0x000083e7
        send_frame.data[1] = (proto_spd >> 24) & 0xff;
        send_frame.data[2] = (proto_spd >> 16) & 0xff;
        send_frame.data[3] = (proto_spd >> 8) & 0xff;
        send_frame.data[4] = proto_spd & 0xff;

        float f_current_a = current_thread;
        float CURRENT_MIN = 0;
        float CURRENT_MAX = 65.536;
        uint16_t proto_current;

        if (f_current_a <= CURRENT_MIN)
        {
            proto_current = 0;
        }
        else if (f_current_a >= SPD_MAX)
        {
            proto_current = 65535;
        }
        else
        {
            proto_current = ((f_current_a - CURRENT_MIN) / (CURRENT_MAX - CURRENT_MIN)) * 65535.0f;
        }

        // cmd.bits.current_threshold_proto = proto_current;
        // 设置电流阈值
        send_frame.data[5] = (proto_current >> 8) & 0xff;
        send_frame.data[6] = proto_current & 0xff;
        if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -1;
        }
        return 0;
    }
    /***
     * @brief 设置电机力位混合控制
     * @param phy 力位混合控制物理值
     * @return int 0：成功 -1：失败
     */
    int EMA_Motor::ema_set_pvt()
    {
        struct can_frame send_frame;
        memset(&send_frame, 0, sizeof(send_frame));

        if (joint_id_ < 0x1 || joint_id_ >= 0x7FF)
        {
            return -1;
        }
        unsigned int can_id = (0x2E << 8) | joint_id_ | EXT_FRAME_FLAG; // 标识符为0x2E+ID

        send_frame.can_id = can_id;
        send_frame.can_dlc = 8;


         // kp set
        uint16_t kp_proto = ema_kp_to_proto(phy_cmd_->kp_phy);
        // kd set
        uint16_t kd_proto = ema_kd_to_proto(phy_cmd_->kd_phy);
        send_frame.data[0] = ((phy_cmd_->motor_mode & 0x07) << 5) | ((kp_proto & 0xf80) >> 7);
        send_frame.data[1] = (kp_proto & 0x7f) << 1 | (kd_proto & 0x100) >> 8;
        send_frame.data[2] = kd_proto & 0xff;

        // pos set 依据手册pos不可能为0???????????????????????????????
        uint32_t pos_proto = ema_pos_to_proto(phy_cmd_->pos_phy_du); // 0x8bb8
        send_frame.data[3] |= (pos_proto >> 8) & 0xff;
        send_frame.data[4] |= pos_proto & 0xff;

        // spd set
        uint16_t spd_proto = ema_spd_to_proto(phy_cmd_->spd_phy_rpm);
        uint16_t torque_proto = ema_torque_to_proto(phy_cmd_->torque_phy_nm);
        send_frame.data[5] = (spd_proto >> 4) & 0xff;
        send_frame.data[6] = (spd_proto & 0xf) << 4 | ((torque_proto & 0xf00) >> 8);
        send_frame.data[7] = torque_proto & 0xff;

        if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -1;
        }
        return 0;
    }
    /***
     * @brief 设置电机转矩
     * @return int 0：成功 -1：失败
     */
    int EMA_Motor::ema_set_torque()
    {
        return 0;
    }
    /*
    EMA协议
    ema_set_motor_id: 设置can总线通讯的电机ID
    @socketcan_fd: 打开的can总线对应的文件描述符。
    @old_id: 电机的原始id。
    @new_id: 电机id要设置的新id。
     */
    int EMA_Motor::ema_set_motor_id(int socketcan_fd, uint16_t old_id, uint16_t new_id)
    {
        if (new_id < 0x01 || new_id >= 0x7FF || old_id < 0x1 || old_id >= 0x7FF)
        {
            LOG_ERROR("INVALID ID.\n");
            return -1;
        }

        struct can_frame send_frame, recv_frame;
        UN_EMA_IdSetCmd cmd_un;

        cmd_un.bits.old_id_high = 0x00;  // 旧电机ID高8位设置为0，通常ID的高8位没有用到。
        cmd_un.bits.old_id_low = old_id; // 旧电机ID的低8位
        cmd_un.bits.magic0 = 0x00;
        cmd_un.bits.magic1 = 0x04;
        cmd_un.bits.new_id_high = 0x00;
        cmd_un.bits.new_id_low = new_id;

        send_frame.can_id = 0x7FF | EXT_FRAME_FLAG; // 标识符为0x7FF
        send_frame.can_dlc = 6;                     // 数据实际长度为6个字节
        memcpy(send_frame.data, cmd_un.data, 6);

        fprintf(stderr, "**********************************\n");
        fprintf(stderr, "can frame data: ");
        for (int i = 0; i < 6; i++)
        {
            fprintf(stderr, "%#04x ", send_frame.data[i]);
        }
        fprintf(stderr, "\n\n");

        if (write(socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            LOG_ERROR("write ERROR!\n");
            return -2;
        }

        struct timespec times = {0, 500000}; // delay 500us
        nanosleep(&times, NULL);

        ssize_t ret = read(socketcan_fd, &recv_frame, sizeof(recv_frame));
        if (ret < 0)
        {
            perror("read fail.");
            exit(1);
        }
        else if (ret < (ssize_t)sizeof(recv_frame))
        {
            LOG_ERROR("Uncomplete read.\n");
            exit(1);
        }
        else
        {
            LOG_INFO("read frame OK.\n");
        }

        UN_EMA_IdSetResp resp_un;
        memcpy(resp_un.data, recv_frame.data, 4);

        for (int i = 0; i < 4; i++)
        {
            LOG_INFO("recv_frame.data[%d] = %#x\n", i, recv_frame.data[i]);
        }

        return resp_un.bits.resp == 0x03 ? 0 : -3;
    }

    /*
    EMA协议
    ema_query_motor_id: 查询can总线的通讯ID
    @socketcan_fd: 打开的can总线对应的文件描述符。
    接口返回成功时返回can总线的通讯ID，失败返回-1。
     */
    int EMA_Motor::ema_query_motor_id()
    {
        struct can_frame send_frame, recv_frame;
        UN_EMA_IdQueryCmd cmd_un;
        cmd_un.bits.magic0 = 0xFF;
        cmd_un.bits.magic1 = 0xFF;
        cmd_un.bits.cmd = 0x00;
        cmd_un.bits.reserved = 0x82;

        send_frame.can_id = 0x7FF | EXT_FRAME_FLAG; // 标识符为0x7FF
        send_frame.can_dlc = 4;                     // 数据字节长度为4个字节
        memcpy(send_frame.data, cmd_un.data, 4);

        fprintf(stderr, "**********************************\n");
        fprintf(stderr, "can frame data: ");
        for (int i = 0; i < 4; i++)
        {
            fprintf(stderr, "%#04x ", send_frame.data[i]);
        }
        fprintf(stderr, "\n\n");

        if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -2;
        }

        struct timespec times = {0, 500000}; // delay 500us
        nanosleep(&times, NULL);

        ssize_t ret = read(socketcan_fd_, &recv_frame, sizeof(recv_frame));
        if (ret < 0)
        {
            perror("read fail.");
            exit(1);
        }
        else if (ret < (ssize_t)sizeof(recv_frame))
        {
            LOG_ERROR("Uncomplete read.\n");
            exit(1);
        }
        else
        {
            LOG_INFO("read frame OK.\n");
        }

        int motor_id = 0;

        UN_EMA_IdQueryResp resp_un;
        memcpy(resp_un.data, recv_frame.data, 5);

        if (resp_un.bits.magic0 == 0xFF && resp_un.bits.magic1 == 0xFF && resp_un.bits.resp == 0x01)
        {
            motor_id = recv_frame.data[4];
            return motor_id;
        }

        return -3;
    }

    /*
    EMA协议
    ema_set_motor_zeropoint: 设置当前位置为零点
    @socketcan_fd: 打开的can总线对应的文件描述符。
    @motor_id: 电机的通讯ID。
    设置成功返回0，失败返回-1。
     */
    int EMA_Motor::ema_set_motor_zeropoint()
    {
        if (joint_id_ < 0x01 || joint_id_ >= 0x7FF)
        {
            return -1;
        }

        struct can_frame send_frame, recv_frame;
        UN_EMA_ZeroPointSetCmd cmd_un;

        cmd_un.bits.id_high = 0x00;     // 旧电机ID高8位设置为0，通常ID的高8位没有用到
        cmd_un.bits.id_low = joint_id_; // 电机低8位赋值给低8位
        cmd_un.bits.cmd = 0x00;         // 控制器发送的指令
        cmd_un.bits.reserved = 0x03;    // 具体指令的行为,设置当前位置为零点

        send_frame.can_id = 0x7FF | EXT_FRAME_FLAG; // 标识符为0x7FF
        send_frame.can_dlc = 4;                     // 数据实际长度为4个字节
        memcpy(send_frame.data, cmd_un.data, 4);

        fprintf(stderr, "**********************************\n");
        fprintf(stderr, "can frame data: ");
        for (int i = 0; i < 4; i++)
        {
            fprintf(stderr, "%#04x ", send_frame.data[i]);
        }
        fprintf(stderr, "\n\n");

        if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -2;
        }

        struct timespec times = {0, 500000}; // delay 500us
        nanosleep(&times, NULL);

        ssize_t nbytes = read(socketcan_fd_, &recv_frame, sizeof(recv_frame));

        UN_EMA_ZeroPointSetResp resp_un;
        memcpy(resp_un.data, recv_frame.data, 4);

        return resp_un.bits.resp == 0x03 ? 0 : -3;
    }

    /*
    EMA协议
    ema_enable_motor_heartbeat_data: 心跳数据使能
    @socketcan_fd: 打开的can总线对应的文件描述符。
    @motor_id: 电机的通讯ID。
    设置成功返回0，失败返回-1
     */
    int EMA_Motor::ema_enable_motor_heartbeat_data()
    {
        if (joint_id_ < 0x01 || joint_id_ >= 0x7FF)
        {
            return -1;
        }

        struct can_frame send_frame, recv_frame;
        UN_EMA_HeartBeatdataEnableCmd cmd_un;

        cmd_un.bits.id_high = 0x00;     // 旧电机ID高8位设置为0，通常ID的高8位没有用到
        cmd_un.bits.id_low = joint_id_; // 电机低8位赋值给低8位
        cmd_un.bits.cmd = 0x00;         // 控制器发送的指令
        cmd_un.bits.reserved = 0x05;    // 具体指令的行为,心跳数据使能

        send_frame.can_id = 0x7FF | EXT_FRAME_FLAG; // 标识符为0x7FF
        send_frame.can_dlc = 4;                     // 数据实际长度为4个字节
        memcpy(send_frame.data, cmd_un.data, 4);

        fprintf(stderr, "**********************************\n");
        fprintf(stderr, "can frame data: ");
        for (int i = 0; i < 4; i++)
        {
            fprintf(stderr, "%#04x ", send_frame.data[i]);
        }
        fprintf(stderr, "\n\n");

        if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -2;
        }

        struct timespec times = {0, 500000}; // delay 500us
        nanosleep(&times, NULL);

        ssize_t nbytes = read(socketcan_fd_, &recv_frame, sizeof(recv_frame));

        UN_EMA_HeartBeatdataEnableResp resp_un;
        memcpy(resp_un.data, recv_frame.data, 4);

        return resp_un.bits.resp == 0x05 ? 0 : -3;
    }

    /*
    EMA协议
    ema_disable_motor_heartbeat_data: 心跳数据禁止
    @socketcan_fd: 打开的can总线对应的文件描述符。
    @motor_id: 电机的通讯ID。
    设置成功返回0，失败返回-1
     */
    int EMA_Motor::ema_disable_motor_heartbeat_data()
    {
        if (joint_id_ < 0x01 || joint_id_ >= 0x7FF)
        {
            return -1;
        }

        struct can_frame send_frame, recv_frame;
        UN_EMA_HeartBeatdataDisableCmd cmd_un;

        cmd_un.bits.id_high = 0x00;     // 旧电机ID高8位设置为0，通常ID的高8位没有用到
        cmd_un.bits.id_low = joint_id_; // 电机低8位赋值给低8位
        cmd_un.bits.cmd = 0x00;         // 控制器发送的指令
        cmd_un.bits.reserved = 0x06;    // 具体指令的行为,心跳数据禁止

        send_frame.can_id = 0x7FF | EXT_FRAME_FLAG; // 标识符为0x7FF, 传输帧为扩展帧
        send_frame.can_dlc = 4;                     // 数据实际长度为4个字节
        memcpy(send_frame.data, cmd_un.data, 4);

        fprintf(stderr, "**********************************\n");
        fprintf(stderr, "can frame data: ");
        for (int i = 0; i < 4; i++)
        {
            fprintf(stderr, "%#04x ", send_frame.data[i]);
        }
        fprintf(stderr, "\n\n");

        if (write(socketcan_fd_, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -2;
        }

        struct timespec times = {0, 500000}; // delay 500us
        nanosleep(&times, NULL);

        ssize_t nbytes = read(socketcan_fd_, &recv_frame, sizeof(recv_frame));

        UN_EMA_HeartBeatdataDisableResp resp_un;
        memcpy(resp_un.data, recv_frame.data, 4);

        return resp_un.bits.resp == 0x06 ? 0 : -3;
    }

    /*
    EMA协议
    ema_query_motor_argument: 查询电机控制参数，当前位置、当前速度、当前电流、当前功率、当前电压
    当前电机温度、当前驱动器温度
    @socketcan_fd:  打开的can总线对应的文件描述符。
    @motor_id:  电机的通讯ID。
    @checkcode: 查询代码,查询代码如下枚举常量
    enum EMA_MotorCtrCheckCode {
    EMA_CHECK_RESERVED = 0x00,    // 0x00,保留
    EMA_CHECK_POSITION = 0x01,    // 查询当前位置
    EMA_CHECK_RATE = 0x02,        // 查询当前速度
    EMA_CHECK_CURRENT = 0x03,     // 查询当前电流
    EMA_CHECK_POWER = 0x04,       // 查询当前功率
    EMA_CHECK_VOLTAGE = 0x05,     // 查询当前电压
    EMA_CHECK_MOTO_TEMP = 0x06,   // 查询当前电机温度
    EMA_CHECK_DRIVE_TEMP = 0x07   // 查询当前驱动器温度
    };
    @value_phy: 根据查询代码返回的具体查询的参数的物理值
    成功返回0，失败返回-1。
     */
    int EMA_Motor::ema_query_motor_argument(int socketcan_fd, uint16_t motor_id, uint8_t checkcode,
                                            float *value_phy)
    {
        if (motor_id < 0x01 || motor_id >= 0x7FF || NULL == value_phy)
        {
            return -1;
        }

        if (checkcode <= EMA_CHECK_RESERVED || checkcode > EMA_CHECK_DRIVE_TEMP)
        {
            return -2;
        }

        struct can_frame send_frame, recv_frame;
        UN_EMA_CtrArgCheckCmd cmd_un;

        // 联调调整了协议数据的保留数据uint5和电机模式uint3的高低位置
        cmd_un.bits.reserved = 0x0;        // 具体指令的行为,心跳数据禁止,低5位
        cmd_un.bits.motor_mode = 0x7;      // 电机模式固定为0x07, uint3，高三位
        cmd_un.bits.checkcode = checkcode; // 1-7

        unsigned int can_id = (0x2F << 8) | motor_id | EXT_FRAME_FLAG; // 标识符为0x2f5a

        send_frame.can_id = can_id;
        send_frame.can_dlc = 2; // 数据实际长度为2个字节
        memcpy(send_frame.data, cmd_un.data, 2);

        // fprintf(stderr, "**********************************\n");
        // fprintf(stderr, "can frame data: ");
        // for (int i = 0; i < 2; i++) {
        // 	fprintf(stderr, "%#04x ", send_frame.data[i]);
        // }
        // fprintf(stderr, "\n\n");

        if (write(socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -3;
        }

        struct timespec times = {0, 500000}; // delay 500us
        nanosleep(&times, NULL);

        ssize_t ret = read(socketcan_fd, &recv_frame, sizeof(recv_frame));
        if (ret < 0)
        {
            perror("read fail.");
            exit(1);
        }
        else if (ret < (ssize_t)sizeof(recv_frame))
        {
            LOG_ERROR("Uncomplete read.\n");
            exit(1);
        }
        else
        {
            // LOG_INFO("read frame OK.\n");
            // do nothing
        }

        UN_EMA_CtrArgCheckResp resp_un;
        memcpy(resp_un.data, recv_frame.data, 4);

        if (resp_un.bits.respcode != checkcode)
        {
            return -4;
        }

        uint16_t respdata = ((resp_un.bits.respdata & 0xff) << 8) | ((resp_un.bits.respdata >> 8) & 0xff); // uint16（0-65535））
        // fprintf(stderr, "读取的16位反馈数据的值为：十六进制值:%#06x, 十进制值: %u\n",
        // 		respdata, respdata);
        float tmpvalue;

        switch (checkcode)
        {
        case EMA_CHECK_POSITION:
            tmpvalue = (respdata - (32768.0f - 18000.0f)) * 360.0f / 36000.0f - 180; // 最新协议文档变为:-180~180[(32768-18000) ~ (32768+18000))]
            break;
        case EMA_CHECK_RATE:
            tmpvalue = (respdata - (2048 - 1000)) * 409.6f / 2000.0f - 204.8; // 最新协议文档变为：-204.8~+204.8[(2048-1000) ~ (2048+1000)], 这部分还需要确认
            break;
        case EMA_CHECK_CURRENT:
            tmpvalue = (respdata * 256.0f) / 4095.0f;
            break;
        case EMA_CHECK_POWER:
            tmpvalue = (respdata * 16384.0f) / 4095.0f;
            break;
        case EMA_CHECK_VOLTAGE:
            tmpvalue = (respdata * 128.0f) / 4095.0f;
            break;
        case EMA_CHECK_MOTO_TEMP:
            tmpvalue = respdata - 55.0f; // 最新协议文档变为-55度到200度对应0~255
            break;
        case EMA_CHECK_DRIVE_TEMP:
            tmpvalue = respdata - 55.0f; // 最新协议文档变为-55度到200度对应0~255
            break;
        default:
            return -5;
        }

        *value_phy = tmpvalue;

        return 0;
    }

    /*
    EMA协议，for proto
    ema_send_forceposition_hybrid_cmd: 力位混控，混控接口，设置KP、KD、期望位置、期望速度、期望扭矩
    @socketcan_fd:  打开的can总线对应的文件描述符。
    @motor_id:  电机的通讯ID。
    @cmd：联合体类型的参数，传递要混合设置的参数，数据为协议值
    成功返回0，失败返回-1。
    */
    int EMA_Motor::ema_send_forceposition_hybrid_cmd(int socketcan_fd, uint16_t motor_id, const UN_EMA_ForcePositionHybridCmd *cmd)
    {
        if (!cmd || motor_id < 0x01 || motor_id >= 0x7FF)
        {
            return -1;
        }

        struct can_frame send_frame, recv_frame;
        memset(&send_frame, 0, sizeof(send_frame));

        unsigned int can_id = (0x2E << 8) | motor_id | EXT_FRAME_FLAG; // 标识符为0x2E+ID

        send_frame.can_id = can_id;
        send_frame.can_dlc = 8;
        memcpy(send_frame.data, cmd->data, 8); // 直接使用联合体数据

        // fprintf(stderr, "**********************************\n");
        // fprintf(stderr, "can frame data: ");
        // for (int i = 0; i < 8; i++) {
        // 	fprintf(stderr, "%#04x ", send_frame.data[i]);
        // }
        // fprintf(stderr, "\n\n");

        if (write(socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -2;
        }

        struct timespec times = {0, 500000}; // delay 500us
        nanosleep(&times, NULL);

        ssize_t nbytes = read(socketcan_fd, &recv_frame, sizeof(recv_frame));

        return 0;
    }

    /*
    EMA协议，for user
    ema_send_forceposition_hybrid: 力位混控，混控接口，设置KP、KD、期望位置、期望速度、期望扭矩
    @socketcan_fd:  打开的can总线对应的文件描述符。
    @motor_id:  电机的通讯ID。
    @phy：结构体类型的参数，传递要混合设置的参数，数据为物理值
    成功返回0，失败返回-1。
    */
    int EMA_Motor::ema_send_forceposition_hybrid(int socketcan_fd, uint16_t motor_id, const EMA_ForcePositionHybridCmd *phy)
    {
        if (!phy || motor_id < 0x1 || motor_id >= 0x7FF)
        {
            return -1;
        }

        UN_EMA_ForcePositionHybridCmd cmd;
        memset(&cmd, 0, sizeof(cmd));

        // LOG_INFO("KP: %#x\n",ema_kp_to_proto(phy->kp_phy));
        // LOG_INFO("POS: %#x\n",ema_pos_to_proto(phy->pos_phy_du));

        // kp set
        uint16_t kp_proto = ema_kp_to_proto(phy->kp_phy);
        // kd set
        uint16_t kd_proto = ema_kd_to_proto(phy->kd_phy);

        LOG_INFO("KP: %#x\n", kp_proto);
        LOG_INFO("KD: %#x\n", kd_proto);

        cmd.data[0] = ((phy->motor_mode & 0x07) << 5) | ((kp_proto & 0xf80) >> 7);
        LOG_INFO("data[0]: %#x\n", cmd.data[0]);

        cmd.data[1] = (kp_proto & 0x7f) << 1 | (kd_proto & 0x100) >> 8;
        LOG_INFO("data[1]: %#x\n", cmd.data[1]);

        cmd.data[2] = kd_proto & 0xff;

        // pos set 依据手册pos不可能为0???????????????????????????????
        uint32_t pos_proto = ema_pos_to_proto(phy->pos_phy_du); // 0x8bb8
        LOG_INFO("POS: %#x\n", pos_proto);
        cmd.data[3] |= (pos_proto >> 8) & 0xff;
        cmd.data[4] |= pos_proto & 0xff;

        // spd set
        uint16_t spd_proto = ema_spd_to_proto(phy->spd_phy_rpm);
        uint16_t torque_proto = ema_torque_to_proto(phy->torque_phy_nm);

        LOG_INFO("SPD: %#x\n", spd_proto);
        LOG_INFO("TORQUE: %#x\n", torque_proto);

        cmd.data[5] = (spd_proto >> 4) & 0xff;

        cmd.data[6] = (spd_proto & 0xf) << 4 | ((torque_proto & 0xf00) >> 8);

        cmd.data[7] = torque_proto & 0xff;

        return ema_send_forceposition_hybrid_cmd(socketcan_fd, motor_id, &cmd);
    }

    /*
    EMA协议，for proto
    ema_motor_position_control_cmd: 电机位置控制
    @socketcan_fd:  打开的can总线对应的文件描述符。
    @motor_id:  电机的通讯ID。
    @cmd：联合体类型的参数，传递控制模式指令数据
    成功返回0，失败返回-1。
    */
    int EMA_Motor::ema_motor_position_control_cmd(int socketcan_fd, uint16_t motor_id, const UN_EMA_PositionControlCmd *cmd)
    {
        if (!cmd || motor_id < 0x01 || motor_id >= 0x7FF)
        {
            return -1;
        }

        struct can_frame send_frame, recv_frame;
        memset(&send_frame, 0, sizeof(send_frame));

        unsigned int can_id = (0x04 << 8) | motor_id | EXT_FRAME_FLAG;

        send_frame.can_id = can_id;
        send_frame.can_dlc = 8;                // 位置控制指令数据共8个字节
        memcpy(send_frame.data, cmd->data, 8); // 直接使用联合体数据

        fprintf(stderr, "**********************************\n");
        fprintf(stderr, "can frame data: ");
        for (int i = 0; i < 8; i++)
        {
            fprintf(stderr, "%#04x ", send_frame.data[i]);
        }
        fprintf(stderr, "\n\n");

        if (write(socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -2;
        }

        struct timespec times = {0, 500000}; // delay 500us
        nanosleep(&times, NULL);

        ssize_t nbytes = read(socketcan_fd, &recv_frame, sizeof(recv_frame));

        return 0;
    }

    /*
    EMA协议, for user
    ema_motor_position_control: 电机位置控制
    @socketcan_fd:  打开的can总线对应的文件描述符。
    @motor_id:  电机的通讯ID。
    @cmd：结构体类型的参数，传递控制模式指令数据，所有数据使用物理值
    成功返回0，失败返回-1。
     */
    int EMA_Motor::ema_motor_position_control(int socketcan_fd, uint16_t motor_id, const EMA_PositionControlCmd *phy)
    {
        if (!phy || motor_id < 0x1 || motor_id >= 0x7FF)
        {
            return -1;
        }

        UN_EMA_PositionControlCmd cmd;
        memset(&cmd, 0, sizeof(cmd));

        // data[0]字节设置：电机模式uint3、预留uint3、报文状态uint2设置
        cmd.data[0] |= (phy->motor_mode & 0x7) << 5;
        cmd.data[0] |= (phy->reserved & 0x7) << 2;
        cmd.data[0] |= phy->packet_status & 0x3;

        // LOG_INFO("data[0] = %#04x\n", cmd.data[0]);

        float f_pos_du = phy->pos_desired_du;
        float POS_MIN = -180;
        float POS_MAX = 180;
        uint32_t proto_pos = 0;

        if (f_pos_du <= POS_MIN)
        {
            proto_pos = 32768 - 18000;
        }
        else if (f_pos_du >= POS_MAX)
        {
            proto_pos = 32768 + 18000;
        }
        else
        {
            proto_pos = ((((f_pos_du - POS_MIN) / (POS_MAX - POS_MIN)) * 36000.0f) + 32768 - 18000);
        }
        // LOG_INFO("proto_pos = %#010x\n", proto_pos);

        // 位置uint32_t的4个字节依次从高字节到低字节
        cmd.data[1] = (proto_pos >> 24) & 0xff;
        cmd.data[2] = (proto_pos >> 16) & 0xff;
        cmd.data[3] = (proto_pos >> 8) & 0xff;
        cmd.data[4] = proto_pos & 0xff;

        float f_spd_rpm = phy->spd_desired_rpm;
        float SPD_MIN = 0;
        float SPD_MAX = 409.5;
        uint16_t proto_spd;

        if (f_spd_rpm <= SPD_MIN)
        {
            proto_spd = 0;
        }
        else if (f_spd_rpm >= SPD_MAX)
        {
            proto_spd = 4095;
        }
        else
        {
            proto_spd = ((f_spd_rpm - SPD_MIN) / (SPD_MAX - SPD_MIN)) * 4095.0f;
        }
        // LOG_INFO("proto_spd = %#06x\n", proto_spd);

        // cmd.bits.spd_desired_proto = proto_spd;
        // 期望速度uint12设置
        cmd.data[5] = (proto_spd >> 4) & 0xff;
        cmd.data[6] |= (proto_spd & 0xf) << 4;

        float f_current_a = phy->current_threshold_a;
        float CURRENT_MIN = 0;
        float CURRENT_MAX = 40.95;
        uint16_t proto_current;

        if (f_current_a <= CURRENT_MIN)
        {
            proto_current = 0;
        }
        else if (f_spd_rpm >= SPD_MAX)
        {
            proto_current = 4095;
        }
        else
        {
            proto_current = ((f_current_a - CURRENT_MIN) / (CURRENT_MAX - CURRENT_MIN)) * 4095.0f;
        }

        // LOG_INFO("proto_current = %#06x\n", proto_current);

        // cmd.bits.current_threshold_proto = proto_current;
        // 电流阈值uint12设置
        cmd.data[6] |= (proto_current >> 8) & 0xf;
        cmd.data[7] = proto_current & 0xff;

        return ema_motor_position_control_cmd(socketcan_fd, motor_id, &cmd);
    }

    /*
    EMA协议, for proto
    ema_motor_speed_control_cmd: 电机速度控制
    @socketcan_fd:  打开的can总线对应的文件描述符。
    @motor_id:  电机的通讯ID。
    @cmd：联合体类型的参数，传递控制模式指令数据，所有数据对应协议数据
    成功返回0，失败返回-1
    */
    int EMA_Motor::ema_motor_speed_control_cmd(int socketcan_fd, uint16_t motor_id, const UN_EMA_SpeedControlCmd *cmd)
    {
        if (!cmd || motor_id < 0x01 || motor_id >= 0x7FF)
        {
            return -1;
        }

        struct can_frame send_frame, recv_frame;
        memset(&send_frame, 0, sizeof(send_frame));

        unsigned int can_id = (0x03 << 8) | motor_id | EXT_FRAME_FLAG;

        send_frame.can_id = can_id;
        send_frame.can_dlc = 7;                // 速度控制模式指令数据共7个字节
        memcpy(send_frame.data, cmd->data, 7); // 直接使用联合体数据

        fprintf(stderr, "**********************************\n");
        fprintf(stderr, "can frame data: ");
        for (int i = 0; i < 7; i++)
        {
            fprintf(stderr, "%#04x ", send_frame.data[i]);
        }
        fprintf(stderr, "\n\n");

        if (write(socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -2;
        }

        struct timespec times = {0, 500000}; // delay 500us
        nanosleep(&times, NULL);

        int ret = read(socketcan_fd, &recv_frame, sizeof(recv_frame));
        if (ret < 0)
        {
            perror("read can frame.");
            exit(1);
        }
        else if (ret < (int)sizeof(recv_frame))
        {
            perror("Uncompletely read can frame.");
            exit(1);
        }

        return 0;
    }

    /*
    EMA协议, for user
    ema_motor_speed_control: 电机速度控制
    @socketcan_fd:  打开的can总线对应的文件描述符。
    @motor_id:  电机的通讯ID。
    @phy：结构体类型的参数，传递控制模式指令数据，所有数据对应物理值
    成功返回0，失败返回-1。
     */
    int EMA_Motor::ema_motor_speed_control(int socketcan_fd, uint16_t motor_id, const EMA_SpeedControlCmd *phy)
    {
        if (!phy || motor_id < 0x1 || motor_id >= 0x7FF)
        {
            return -1;
        }

        UN_EMA_SpeedControlCmd cmd;
        memset(&cmd, 0, sizeof(cmd));

        /*
            cmd.bits.motor_mode = phy->motor_mode;
            cmd.bits.reserved = phy->reserved;
            cmd.bits.packet_status = phy->packet_status;
         */

        // data[0]字节设置：电机模式uint3、预留uint3、报文状态uint2设置
        cmd.data[0] |= (phy->motor_mode & 0x7) << 5;
        cmd.data[0] |= (phy->reserved & 0x7) << 2;
        cmd.data[0] |= phy->packet_status & 0x3;

        // LOG_INFO("data[0] = %#04x\n", cmd.data[0]);

        float f_spd_rpm = phy->spd_desired_rpm;
        float SPD_MIN = -327.68f;
        float SPD_MAX = 327.68f;
        uint32_t proto_spd;

        if (f_spd_rpm <= SPD_MIN)
        {
            proto_spd = 0;
        }
        else if (f_spd_rpm >= SPD_MAX)
        {
            proto_spd = 65535;
        }
        else
        {
            proto_spd = ((f_spd_rpm - SPD_MIN) / (SPD_MAX - SPD_MIN)) * 65535.0f;
        }

        // LOG_INFO("proto_spd = %#010x\n", proto_spd);

        // cmd.bits.spd_desired_proto = proto_spd;
        // 设置期望速度uint32,由高字节到低字节,0x000083e7
        cmd.data[1] = (proto_spd >> 24) & 0xff;
        cmd.data[2] = (proto_spd >> 16) & 0xff;
        cmd.data[3] = (proto_spd >> 8) & 0xff;
        cmd.data[4] = proto_spd & 0xff;

        float f_current_a = phy->current_threshold_a;
        float CURRENT_MIN = 0;
        float CURRENT_MAX = 65.536;
        uint16_t proto_current;

        if (f_current_a <= CURRENT_MIN)
        {
            proto_current = 0;
        }
        else if (f_current_a >= SPD_MAX)
        {
            proto_current = 65535;
        }
        else
        {
            proto_current = ((f_current_a - CURRENT_MIN) / (CURRENT_MAX - CURRENT_MIN)) * 65535.0f;
        }
        // LOG_INFO("proto_current = %#06x\n", proto_current);

        // cmd.bits.current_threshold_proto = proto_current;
        // 设置电流阈值
        cmd.data[5] = (proto_current >> 8) & 0xff;
        cmd.data[6] = proto_current & 0xff;

        return ema_motor_speed_control_cmd(socketcan_fd, motor_id, &cmd);
    }

    /*
    EMA协议, for proto
    ema_motor_current_torque_Control_cmd: 电机电流、转矩控制模式和刹车控制(use proto data)
    @socketcan_fd:  打开的can总线对应的文件描述符。
    @motor_id:  电机的通讯ID。
    @cmd：联合体类型的参数，传递电机电流、转矩控制模式和刹车控制指令数据
    成功返回0，失败返回-1。
     */
    int EMA_Motor::ema_motor_current_torque_Control_cmd(int socketcan_fd, uint16_t motor_id, const UN_EMA_CurrentTorqueControlCmd *cmd)
    {
        if (!cmd || motor_id < 0x01 || motor_id >= 0x7FF)
        {
            return -1;
        }

        struct can_frame send_frame, recv_frame;
        memset(&send_frame, 0, sizeof(send_frame));

        unsigned int can_id = (0x02 << 8) | motor_id | EXT_FRAME_FLAG; // 标识符为0x02+ID

        send_frame.can_id = can_id;
        send_frame.can_dlc = 3;                // 协议数据的字节总数为3字节
        memcpy(send_frame.data, cmd->data, 3); // 直接使用联合体数据

        fprintf(stderr, "\ncan frame data: ");
        for (int i = 0; i < 3; i++)
        {
            fprintf(stderr, "%#04x ", send_frame.data[i]);
        }
        fprintf(stderr, "\n\n");

        if (write(socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
        {
            return -1;
        }

        struct timespec times = {0, 50000}; // delay 5ms
        nanosleep(&times, NULL);

        ssize_t nbytes = read(socketcan_fd, &recv_frame, sizeof(recv_frame));

        return 0;
    }

    /*
       EMA协议, for user
    ema_motor_current_torque_Control: 电机电流、转矩控制模式和刹车控制(use physical data)
    @socketcan_fd:  打开的can总线对应的文件描述符。
    @motor_id:  电机的通讯ID。
    @phy：结构体参数，传递电机电流、转矩控制模式和刹车控制指令数据
    成功返回0，失败返回-1。
     */
    int EMA_Motor::ema_motor_current_torque_Control(int socketcan_fd, uint16_t motor_id, const EMA_CurrentTorqueControlCmd *phy)
    {
        if (NULL == phy || motor_id < 0x1 || motor_id >= 0x7FF)
        {
            return -1;
        }

        UN_EMA_CurrentTorqueControlCmd cmd;
        memset(&cmd, 0, sizeof(cmd));

        /*
           cmd.bits.motor_mode = phy->motor_mode;
           cmd.bits.control_status = phy->control_status;
           cmd.bits.packet_status = phy->packet_status;
         */
        // data[0]字节设置：电机模式uint3、控制状态uint3、报文返回状态uint2设置
        cmd.data[0] |= (phy->motor_mode & 0x7) << 5;
        cmd.data[0] |= (phy->control_status & 0x7) << 2;
        cmd.data[0] |= phy->packet_status & 0x3;

        uint16_t proto_val = 0;
        float f_phyval = phy->current_torque_desired;

        // LOG_INFO("f_phyval = %.2f\n", f_phyval);
        if (phy->control_status == EMA_CTRL_CURRENT)
        {
            float CURRENT_MIN = -327.68f;
            float CURRENT_MAX = 327.68f;
            if (f_phyval <= CURRENT_MIN)
            {
                proto_val = 0;
            }
            else if (f_phyval >= CURRENT_MAX)
            {
                proto_val = 65535;
            }
            else
            {
                proto_val = (((f_phyval - CURRENT_MIN) * 65535.0f) / (CURRENT_MAX - CURRENT_MIN));
            }
        }
        else if (phy->control_status == EMA_CTRL_TORQUE)
        {
            float TORQUE_MIN = -327.68;
            float TORQUE_MAX = 327.68;
            if (f_phyval <= TORQUE_MIN)
            {
                proto_val = 0;
            }
            else if (f_phyval >= TORQUE_MAX)
            {
                proto_val = 65535;
            }
            else
            {
                proto_val = (((f_phyval - TORQUE_MIN) * 65535.0f) / (TORQUE_MAX - TORQUE_MIN));
            }
        }

        // LOG_INFO("proto_val = %#06x\n", proto_val);

        // cmd.bits.current_torque_desired = proto_val;
        // 期望电流/转矩uint16设置
        cmd.data[1] = (proto_val >> 8) & 0xff;
        cmd.data[2] = proto_val & 0xff;

        return ema_motor_current_torque_Control_cmd(socketcan_fd, motor_id, &cmd);
    }

    /*
    EMA协议
    parse_askanswer_feedback_frame: 对问答模式反馈的can帧进行解析，返回物理值
    @frame:  要解析的问答模式反馈的读取到的完整can帧
    @fb:  解析后通过此结构返回
    成功返回0，失败返回-1。
    */
    int EMA_Motor::ema_parse_askanswer_feedback_frame(const struct can_frame *frame, EMA_AskAnswerFeedback *fb)
    {
        if (!frame || !fb || frame->can_dlc != 8)
            return -1;

        UN_EMA_AskAnswerFeedback fb_un;
        memcpy(fb_un.data, frame->data, 8); // 用联合体解析

        int motor_mode = (fb_un.data[0] >> 5) & 0x7;
        int error_code = fb_un.data[0] & 0x1f;
        int pos_proto = (fb_un.data[1] << 8) | fb_un.data[2];
        int spd_proto = (fb_un.data[3] << 4) | ((fb_un.data[4] & 0xf0) >> 4);
        int current_proto = ((fb_un.data[4] & 0xf) << 8) | fb_un.data[5];
        int motor_temp_proto = fb_un.data[6];
        int driver_temp_proto = fb_un.data[7];

        LOG_INFO("motor_mode = %d\n", motor_mode);
        LOG_INFO("error_code = %d\n", error_code);
        LOG_INFO("pos_proto = %d\n", pos_proto);
        LOG_INFO("spd_proto = %d\n", spd_proto);
        LOG_INFO("current_proto = %d\n", current_proto);
        LOG_INFO("fb_un.bits = %d\n", motor_temp_proto);
        LOG_INFO("driver_temp_proto = %d\n", driver_temp_proto);

        // 协议值转物理值
        fb->motor_mode = motor_mode;
        fb->error_code = error_code;
        fb->pos_phy_du = (pos_proto - (32768.0f - 18000.0f)) * 360.0f / 36000.0f - 180.0f;
        fb->spd_phy_rpm = (spd_proto - (2048 - 1000)) * 409.6f / 2000.0f - 204.8f;
        fb->current_phy_a = (current_proto * 256.0f / 4095.0f);
        fb->motor_temp_phy_degree = motor_temp_proto - 55.0f;
        fb->driver_temp_phy_degree = driver_temp_proto - 55.0f;

        LOG_INFO("fb->pos_phy_du = %.2f\n", fb->pos_phy_du);
        LOG_INFO("fb->spd_phy_rpm = %.2f\n", fb->spd_phy_rpm);
        LOG_INFO("fb->current_phy_a = %.2f\n", fb->current_phy_a);
        LOG_INFO("fb->motor_temp_phy_degree = %.2f\n", fb->motor_temp_phy_degree);
        LOG_INFO("fb->driver_temp_phy_degree = %.2f\n", fb->driver_temp_phy_degree);

        return 0;
    }

    void EMA_Motor::set_feadback_data(float pos, float vel, float torque, float motor_temp, float driver_temp, int error_code)
    {
        // std::cout << "pos: " << pos << ", vel: " << vel << ", torque: " << torque << ", motor_temp: " << motor_temp << ", driver_temp: " << driver_temp << ", error_code: " << error_code << std::endl;
        this->pos_phy_ = pos;
        this->velocity_ = vel;
        this->torque_phy_Nm_ = torque;
        this->motor_temp_degree_ = motor_temp;
        this->driver_temp_degree_ = driver_temp;
        this->error_code = error_code;
    }

    /*****************************************************************************************************************************/
    /*****************************************************************************************************************************/
    /*****************************************************************************************************************************/
    /************************************** EMA Control class        *************************************************************/
    /*****************************************************************************************************************************/
    /*****************************************************************************************************************************/
    /*****************************************************************************************************************************/
    EMA_Control::EMA_Control(int socketcan_fd) : socketcan_fd_(socketcan_fd)
    {
        // 初始化电机映射为空
        motors.clear();
        received_frequency_ = 500.0;
        startReceiverThread(thread_priority_);
    }
    EMA_Control::~EMA_Control()
    {
        // 初始化电机映射为空
        terminate_receiver_thread_ = true;
        pthread_join(receiver_thread_id_, nullptr);
        motors.clear();
        if (socketcan_fd_ >= 0) 
        {  // 只有有效才关闭
            close(socketcan_fd_);
            socketcan_fd_ = -1;    // 关闭后立刻置为 -1，防止重复关闭
        }
    }

    void EMA_Control::add_motor(int joint_id)
    {
        motors.emplace(joint_id, std::make_shared<EMA_Motor>(socketcan_fd_, joint_id));
    }

    bool EMA_Control::startReceiverThread(int thread_priority)
    {
        // Frame reception is accomplished in a separate, event-driven thread.
        // See also: https://www.thegeekstuff.com/2012/04/create-threads-in-linux/
        // 标记为false，表示接收线程尚未被请求终止。
        // 这个标志将在需要停止线程时被设置为true.
        terminate_receiver_thread_ = false;
        // 使用pthread_create函数创建一个新线程，该线程将执行socketcan_receiver_thread函数
        // receiver_thread_id_用于存储新创建的线程的标识符。
        // 第四个参数是传递给线程函数的参数，这里是当前SocketCAN类的实例指针（this）。
        int rc = pthread_create(&receiver_thread_id_, nullptr, &EMA_Control::ema_receiver_thread, this);
        if (rc != 0)
        {
            std::cout << "[ERROR] Unable to start receiver thread" << std::endl;
            return false;
        }
        // ROS_INFO("Successfully started receiver thread with ID %lu", receiver_thread_id_);
        std::cout << "[INFO] Successfully started receiver thread with ID " << receiver_thread_id_ << std::endl;
        std::cout << "[INFO] Attempting to set thread priority to " << thread_priority << std::endl;

        sched_param sched{.sched_priority = thread_priority};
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
            sched_param default_sched{.sched_priority = 0};
            pthread_setschedparam(receiver_thread_id_, SCHED_OTHER, &default_sched);
        }
        else
        {
            std::cout << "[INFO] Successfully set real-time scheduling policy (SCHED_FIFO)" << std::endl;
        }

        return true;
    }

    void *EMA_Control::ema_receiver_thread(void *argv)
    {
        /*
         * The first and only argument to this function
         * is the pointer to the object, which started the thread.
         */
        auto *this_ptr = (EMA_Control *)argv;
        // Holds the set of descriptors, that 'select' shall monitor
        // Buffer to store incoming frame
        // 初始化接收CAN帧的缓冲区
        can_frame rx_frame{}; // 使用CAN帧结构体的默认构造函数进行初始化

        // Run until termination signal received
        // std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        this_ptr->receiver_thread_running_ = true; // 标记接收线程正在运行
        std::cout << "[INFO] Receiver thread started, sock_fd_: " << this_ptr->socketcan_fd_ << std::endl;

        // 循环运行，直到接收到终止信号
        while (!this_ptr->terminate_receiver_thread_ && this_ptr != nullptr)
        {
            if(!this_ptr->receiver_thread_running_)
            {
                // std::cout << "[EMA] Receiver thread not started, wait for it to start" << std::endl;
                usleep(100000); // 等待100毫秒，确保接收线程被启动
                continue;
            }
            if (this_ptr->motors.empty())
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue; // 空了就等一下再检查
            }
            for (auto m : this_ptr->motors)
            {
                auto start_time = std::chrono::steady_clock::now();
                if (m.second->ema_is_enable())
                {
                    if (m.second->ema_get_mode() == EMA::EMA_MODE_POSITION)
                    {
                        m.second->ema_set_position();
                    }
                    else if (m.second->ema_get_mode() == EMA::EMA_MODE_PVT)
                    {
                        m.second->ema_set_pvt();
                    }
                    else if (m.second->ema_get_mode() == EMA::EMA_MODE_VELOCITY)
                    {
                        m.second->ema_set_velocity();
                    }
                }

                // 获取缓冲区所有的数据，直到为空
                while (1)
                {
                    int len = read(this_ptr->socketcan_fd_, &rx_frame, CAN_MTU);
                    if (len != CAN_MTU)
                    {
                        // std::cerr << "read len: " << len << std::endl;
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
                // auto target_cycle_ms = std::chrono::milliseconds(int(1000.0 / this_ptr->received_frequency_ / this_ptr->motors.size()));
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
        return nullptr;
    }

    void EMA_Control::canframeCallback(const can_frame &frame)
    {
        // 使用std::lock_guard自动管理mutex_的锁定和解锁，以确保线程安全
        // 当guard对象被创建时，它会自动锁定mutex_；当guard对象被销毁（例如，离开作用域时），它会自动解锁mutex_
        std::lock_guard<std::mutex> guard(mutex_);

        unsigned int can_id, mesg_type, error_code;
        float pos_degree, vel_rpm, torque_nm, motor_temp, mos_temp;
        // std::cout << "can frame: " << std::hex << frame.can_id << std::endl;
        if ((frame.can_id >> 8 & 0xff) == 0x09 && (frame.can_id & EXT_FRAME_FLAG)) /* 判断是否为反馈数据帧，且是扩展帧 */
        {
            can_id = frame.can_id & 0xff;
        }
        else
        {
            //std::cout << "非反馈帧 can_id: " << std::hex << frame.can_id << std::endl;
            return;
        }

        if (motors.find(can_id) == motors.end())
        {
            ; // 未找到电机，直接返回, do nothing
        }
        else
        {

            int motor_mode = (frame.data[0] >> 5) & 0x7;
            int error_code = frame.data[0] & 0x1f;
            int pos_proto = (frame.data[1] << 8) | frame.data[2];
            int spd_proto = (frame.data[3] << 4) | ((frame.data[4] & 0xf0) >> 4);
            int torque_proto = ((frame.data[4] & 0xf) << 8) | frame.data[5];
            int motor_temp_proto = frame.data[6];
            int driver_temp_proto = frame.data[7];


            // 协议值转物理值
            mesg_type = motor_mode;
            error_code = error_code;
            pos_degree = (pos_proto - (32768.0f - 31400.0f)) * 6.28f / 62800.0f - 3.14f;
            // std::cout<<"pos_fb:"<<pos_degree<<std::endl;
            vel_rpm = (spd_proto - (2048 - 1000)) * 409.6f / 2000.0f - 204.8f;
            torque_nm = (torque_proto - (2048 - 1000)) * 409.6f / 2000.0f - 204.8f;
            motor_temp = motor_temp_proto - 55.0f;
            mos_temp = driver_temp_proto - 55.0f;
            // 更新电机反馈数据
            motors[can_id]->set_feadback_data(pos_degree, vel_rpm, torque_nm,
                                              motor_temp, mos_temp, error_code);
        }
        return;
    }

};
