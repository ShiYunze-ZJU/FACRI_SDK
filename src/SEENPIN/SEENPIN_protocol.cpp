#include <math.h>
#include <time.h>
#include <sys/time.h>
#include <unistd.h>
#include <stdio.h>
#include <string.h>

#include "SEENPIN/SEENPIN_protocol.hpp"
#include "socketCAN/socketcanunblk.hpp"

const char *Statusword6041[STATUS_ERROR_COUNT] = {
    "FOC控制频率太高",
    "过压报警",
    "欠压报警",
    "电机内部温度过高",
    "控制器温度过高",
    "电机堵转报警",
    "位置超出限制范围",
    "编码器通信异常",
    "编码器故障",
    "过流报警",
    "驱动器通信异常",
    "驱动器故障",
    "驱动寄存器复位"};

namespace seenpin
{
    SEENPIN_Motor::SEENPIN_Motor(uint8_t can_fd, uint8_t device_id)
    {
        this->can_fd = can_fd;
        this->device_id = device_id;

        this->position_ = 0.0f;
        this->speed_ = 0.0f;
        this->current_ = 0.0f;
        this->force_ = 0.0f;

        this->is_enable_ = false;
    }
    SEENPIN_Motor::~SEENPIN_Motor()
    {
    }

    /**
     * enablel_motor - 使能电机或失能电机
     * @socketcan_fd: socketCAN通信描述符
     * @device_id: 电机ID
     * @enable: 非零则使能，否则失能
     ***/
    int SEENPIN_Motor::seenpin_enable_motor(void)
    {
        uint8_t data[7] = {0};
        //                        [5]
        // 使能命令: 00 00 00 00 00 07 00
        data[5] = 0x07;
        if(canfd_bus_send(this->can_fd, 0x200 + this->device_id, data, 7) == 0)
        {
            this->is_enable_ = true;
        }
        else
        {
            this->is_enable_ = false;
        }
        return this->is_enable_;
    }

    /**
     * disable_motor - 失能电机
     * @socketcan_fd: socketCAN通信描述符
     * @device_id: 电机ID
     ***/
    int SEENPIN_Motor::seenpin_disable_motor(void)
    {
        uint8_t data[7] = {0};
        //                        [5]
        // 失能命令: 00 00 00 00 00 04 00
        data[5] = 0x04;
        if(canfd_bus_send(this->can_fd, 0x200 + this->device_id, data, 7) == 0)
        {
            this->is_enable_ = false;
        }
        return 0;
    }

    /*
     * @brief 设置电机位置
     *
     * @param target_position 目标位置,单位是mm
     * @param velocity 速度,单位是mm/s
     * @return int 0:成功 -1:失败
     */
    int SEENPIN_Motor::seenpin_set_position(float position, float velocity)
    {
        save_position_cmd(position, velocity);

        int16_t target_position = (int16_t)(position * 100.0);         // 单位为0.01mm
        uint16_t duration_ms = (uint16_t)(position / velocity * 1000.0); // 单位为0.001s

        uint8_t data[7] = {0};

        // 01 + position + duration + 0F00

        // 0x1代表位置模式
        data[0] = POSITION_MODE;

        // 目标位置 (小端字节序), 单位是0.01mm
        data[1] = target_position & 0xFF;
        data[2] = (target_position >> 8) & 0xFF;

        // 持续时间,单位为ms
        data[3] = duration_ms & 0xFF;
        data[4] = (duration_ms >> 8) & 0xFF;

        // 固定控制字
        data[5] = 0x0F;
        data[6] = 0x00;

        // COB_ID = 0x200 + Node_id, PDO1映射的位置模式发送帧的can通信帧ID。
        return canfd_bus_send(this->can_fd, 0x200 + this->device_id, data, 7);
    }

    /*
     * @brief 设置电机位置
     *
     * @param target_position 目标位置,单位是mm
     * @param velocity 速度,单位是mm/s
     * @return int 0:成功 -1:失败
     */
    int SEENPIN_Motor::seenpin_set_position()
    {
        float position = this->pvt_cmd_.position;
        float velocity = this->pvt_cmd_.speed;

        int16_t target_position = (int16_t)(position * 100.0);         // 单位为0.01mm
        uint16_t duration_ms = (uint16_t)(position / velocity * 1000.0); // 单位为0.001s

        uint8_t data[7] = {0};

        // 01 + position + duration + 0F00

        // 0x1代表位置模式
        data[0] = POSITION_MODE;

        // 目标位置 (小端字节序), 单位是0.01mm
        data[1] = target_position & 0xFF;
        data[2] = (target_position >> 8) & 0xFF;

        // 持续时间,单位为ms
        data[3] = duration_ms & 0xFF;
        data[4] = (duration_ms >> 8) & 0xFF;

        // 固定控制字
        data[5] = 0x0F;
        data[6] = 0x00;

        // COB_ID = 0x200 + Node_id, PDO1映射的位置模式发送帧的can通信帧ID。
        return canfd_bus_send(this->can_fd, 0x200 + this->device_id, data, 7);
    }
    /*
     * @brief 设置电机速度
     *
     * @param target_speed 目标速度,单位是mm/s
     * @param duration_s 持续时间,单位是s
     * @return int 0:成功 -1:失败
     */
    int SEENPIN_Motor::seenpin_set_speed(float target_speed)
    {
        int16_t target_speed_int = (int16_t)(target_speed * 10.0); // 单位为0.1mm/s
        uint16_t duration_ms = 0;                                    // 单位为0.001s 最快时间达到电机速度

        uint8_t data[7] = {0};

        //    target_date.speed = target_speed;

        // 03 + speed + duration + 0F00
        // 0x3代表速度模式
        data[0] = SPEED_MODE;

        // 目标速度 (小端字节序)
        data[1] = target_speed_int & 0xFF;
        data[2] = (target_speed_int >> 8) & 0xFF;

        // 持续时间
        data[3] = duration_ms & 0xFF;
        data[4] = (duration_ms >> 8) & 0xFF;

        data[5] = 0x0F;
        data[6] = 0x00;

        return canfd_bus_send(this->can_fd, 0x200 + this->device_id, data, 7);
    }
    /*
     * @brief 设置电机电流
     *
     * @param target_current 目标电流,单位是A
     * @param duration_s 持续时间,单位是s
     * @return int 0:成功 -1:失败
     */
    int SEENPIN_Motor::seenpin_set_current(float target_current)
    {
        int16_t target_current_int = (int16_t)(target_current * 100.0); // 单位为0.01A
        uint16_t duration_ms = 0;                                         // 单位为0.001s，最快速度达到目标电流

        uint8_t data[7] = {0};

        // 04 + current + duration + 0F00
        data[0] = CURRENT_MODE;

        // 目标电流 (小端字节序)
        data[1] = target_current_int & 0xFF;
        data[2] = (target_current_int >> 8) & 0xFF;

        // 持续时间
        data[3] = duration_ms & 0xFF;
        data[4] = (duration_ms >> 8) & 0xFF;

        data[5] = 0x0F;
        data[6] = 0x00;

        return canfd_bus_send(this->can_fd, 0x200 + this->device_id, data, 7);
    }
    /*
     * @brief 设置电机推力
     *
     * @param target_force 目标推力,单位是N
     * @param duration_s 持续时间,单位是s
     * @return int 0:成功 -1:失败
     */
    int SEENPIN_Motor::seenpin_set_force(float target_force)
    {
        int16_t target_force_int = (int16_t)(target_force); // 单位为0.01N
        uint16_t duration_ms = 0;                           // 单位为0.001s，最快速度达到目标推力

        uint8_t data[7] = {0};

        // 02 + force + duration + 0F00
        data[0] = FORCE_MODE;

        // 目标推力 (小端字节序)
        data[1] = target_force_int & 0xFF;
        data[2] = (target_force_int >> 8) & 0xFF;

        // 持续时间
        data[3] = duration_ms & 0xFF;
        data[4] = (duration_ms >> 8) & 0xFF;

        data[5] = 0x0F;
        data[6] = 0x00;

        return canfd_bus_send(this->can_fd, 0x200 + this->device_id, data, 7);
    }

    /**
     * @brief 设置电机PVT参数
     *
     * @param v_f32_kp kp参数
     * @param v_f32_kd kd参数
     * @param v_f32_q 目标位置,单位是mm
     * @param v_f32_dq 目标速度,单位是mm/s
     * @param v_f32_force 目标推力,单位是N
     * @return int 0:成功 -1:失败
     */
    int SEENPIN_Motor::seenpin_set_pvt(float v_f32_kp, float v_f32_kd, float v_f32_q, float v_f32_dq, float v_f32_force)
    {
        save_pvt_cmd(v_f32_q, v_f32_dq, v_f32_force, v_f32_kp, v_f32_kd);

        uint8_t data[12] = {0};

        int16_t position = v_f32_q * 100; // 1*mm = 0.01*cnt, cnt = 1mm/0.01 = 1mm*100
        int16_t speed = v_f32_dq * 10;
        int16_t thrust = v_f32_force;

        int16_t kp;
        int16_t kd;
        uint8_t kp_precision;
        uint8_t kd_precision;

        pvt_cmd_.position = v_f32_q;
        pvt_cmd_.speed = v_f32_dq;
        pvt_cmd_.thrust = v_f32_force;
        pvt_cmd_.kp = v_f32_kp;
        pvt_cmd_.kd = v_f32_kd;

        float2fixed_round_b4(v_f32_kp, &kp, &kp_precision);
        float2fixed_round_b4(v_f32_kd, &kd, &kd_precision);
        // 目标位置
        data[0] = position & 0xff;
        data[1] = (position >> 8) & 0xff;
        // 目标速度
        data[2] = speed & 0xff;
        data[3] = (speed >> 8) & 0xff;
        // 目标推力
        data[4] = thrust & 0xff;
        data[5] = (thrust >> 8) & 0xff;
        // 目标kp
        data[6] = kp & 0xff;
        data[7] = (kp >> 8) & 0xff;
        // 目标kd
        data[8] = kd & 0xff;
        data[9] = (kd >> 8) & 0xff;
        // kp 精度
        data[10] = kp_precision & 0xff;
        // kd 精度
        data[11] = kd_precision & 0xff;

        return canfd_bus_send(this->can_fd, 0x300 + this->device_id, data, 12);
    }

    /**
     * @brief 设置电机PVT参数
     *
     * @return int 0:成功 -1:失败
     */
    int SEENPIN_Motor::seenpin_set_pvt()
    {
        uint8_t data[12] = {0};
        int16_t position = pvt_cmd_.position * 100; // 1*mm = 0.01*cnt, cnt = 1mm/0.01 = 1mm*100
        int16_t speed = pvt_cmd_.speed * 10;
        int16_t thrust = pvt_cmd_.thrust;
        float kp = pvt_cmd_.kp;
        float kd = pvt_cmd_.kd;

        int16_t kp_int;
        int16_t kd_int;
        uint8_t kp_precision;
        uint8_t kd_precision;

        float2fixed_round_b4(kp, &kp_int, &kp_precision);
        float2fixed_round_b4(kd, &kd_int, &kd_precision);
        // 目标位置
        data[0] = position & 0xff;
        data[1] = (position >> 8) & 0xff;
        // 目标速度
        data[2] = speed & 0xff;
        data[3] = (speed >> 8) & 0xff;
        // 目标推力
        data[4] = thrust & 0xff;
        data[5] = (thrust >> 8) & 0xff;
        // 目标kp
        data[6] = kp_int & 0xff;
        data[7] = (kp_int >> 8) & 0xff;
        // 目标kd
        data[8] = kd_int & 0xff;
        data[9] = (kd_int >> 8) & 0xff;
        // kp 精度
        data[10] = kp_precision & 0xff;
        // kd 精度
        data[11] = kd_precision & 0xff;

        return canfd_bus_send(this->can_fd, 0x300 + this->device_id, data, 12);
    }
    /**
    * @brief 将浮点数转换为固定点格式，采用寻优方法，根据浮点数范围找最优精度
    * @param kpkd_float 输入浮点数
    * @param kpkd_int 输出16位有符号整数指针
    * @param kpkd_a 输出精度字节指针
    **/
    int SEENPIN_Motor::kpkd_float_to_fixed_fast(float kpkd_float, int16_t *kpkd_int, uint8_t *kpkd_a)
    {
        if (kpkd_int == NULL || kpkd_a == NULL)
        {
            return -3;
        }

        // 处理0
        if (kpkd_float == 0.0f)
        {
            *kpkd_int = 0;
            *kpkd_a = 0;
            return 0;
        }

        // 检查溢出
        if (fabsf(kpkd_float) > 32767.0f)
        {
            return -1; // 值过大
        }

        // 计算需要的精度
        float abs_kp = fabsf(kpkd_float);
        int max_kp_a = 0;

        // 确定最大可能的KP_A（基于数值大小）
        if (abs_kp >= 1.0f)
        {
            // 对于大于1的值，KP_A不能太大
            max_kp_a = 15; // 2^15=32768，足够覆盖大部分情况
        }
        else
        {
            // 对于小于1的值，可以尝试更高的KP_A
            // 但要确保kp_int不会太小
            max_kp_a = 255;
        }

        // 二分查找最优KP_A
        int left = 0;
        int right = (max_kp_a > 255) ? 255 : max_kp_a;
        int best_kp_a = 0;
        int16_t best_kp_int = 0;
        float best_error = INFINITY;

        while (left <= right)
        {
            int mid = (left + right) / 2;
            float scale = powf(2.0f, (float)mid);
            float scaled = kpkd_float * scale;

            if (scaled > 32767.0f || scaled < -32768.0f)
            {
                // 当前精度太低，需要降低KP_A
                right = mid - 1;
            }
            else
            {
                // 检查这个精度是否合适
                int16_t test_int = (int16_t)roundf(scaled);
                float actual = test_int / scale;
                float error = fabsf(actual - kpkd_float);

                if (error < best_error)
                {
                    best_error = error;
                    best_kp_a = mid;
                    best_kp_int = test_int;
                }

                // 尝试更高的精度
                left = mid + 1;
            }
        }

        if (best_error == INFINITY)
        {
            return -2; // 无法找到合适的表示
        }

        *kpkd_int = best_kp_int;
        *kpkd_a = (uint8_t)best_kp_a;

        return 0;
    }
    /*
        B_FIXED 2^b    16位有符号对应的f范围   精度（最小步长）      适用场景
        4       16     -2048.0 ~ 2047.996   1/16 ≈0.0062      大f范围，低精度
        8       256    -128.0 ~ 127.996     1/256 ≈0.0039     大f范围，低精度
        10      1024   -32.0 ~ 31.9990      1/1024≈0.00097    中范围，中精度
        12      4096   -8.0 ~ 7.9998        1/4096≈0.00024    小范围，高精度（推荐默认）
        16      65536  -0.5 ~ 0.49998       1/65536≈0.000015  极小范围，超高精度
    */

    /**
    * @brief 将浮点数转换为固定点格式（4位精度），四舍五入法
    * @param f 输入浮点数
    * @param val 输出16位有符号整数指针
    * @param b 输出精度字节指针（4位）
    **/
    void SEENPIN_Motor::float2fixed_round_b4(float f, int16_t *val, uint8_t *b)
    {
        uint8_t B_FIXED = 4;
        *b = (uint8_t)B_FIXED;
        // 四舍五入：正数+0.5，负数-0.5，替代roundf（无库依赖，更快）
        double scaled = f * (1U << B_FIXED);   // 左移B_FIXED位，相当于乘以2^B_FIXED
        if (scaled >= 0.0)
        {
            scaled += 0.5;
        }
        else
        {
            scaled -= 0.5;
        }
        int64_t temp = (int64_t)scaled;

        // 饱和裁剪
        if (temp > INT16_MAX)
        {
            *val = INT16_MAX;
        }
        else if (temp < INT16_MIN)
        {
            *val = INT16_MIN;
        }
        else
        {
            *val = (int16_t)temp;
        }
    }
    int SEENPIN_Motor::seenpin_set_heartbeat(float time_ms)
    {
        uint8_t data[8] = {0};
        uint32_t time_ms_uint32 = *((uint32_t*)&time_ms);

        // 2B171000 + hz + 0000
        data[0] = 0x2F;
        data[1] = 0x17;
        data[2] = 0x10;
        data[3] = 0x00;
        /* 处理频率 */
        if (time_ms < 1.0f)  // 关闭心跳
        {
            data[4] = 0x00; // 0Hz
            data[5] = 0x00;
            data[6] = 0x00;
            data[7] = 0x00;
        }
        else 
        {
            data[4] = (time_ms_uint32 >>  0) & 0xFF;
            data[5] = (time_ms_uint32 >>  8) & 0xFF;
            data[6] = (time_ms_uint32 >> 16) & 0xFF;
            data[7] = (time_ms_uint32 >> 24) & 0xFF;
        }

        return canfd_bus_send(this->can_fd, 0x600 + this->device_id, data, 8);
    }


    /**
     * set_reporting - 使能或禁用连续上报
     * @socketcan_fd: socketCAN通信描述符
     * @device_id: 电机ID
     * @enable: 非零使能，否则禁用
     **/
    int SEENPIN_Motor::seenpin_set_reporting(float time_ms)
    {
        uint8_t data[8] = {0};
        uint32_t time_ms_uint32 = *((uint32_t*)&time_ms);

        // 2f001805 + hz + 0000
        data[0] = 0x2f;
        data[1] = 0x00;
        data[2] = 0x18;
        data[3] = 0x05;

        if (time_ms < 1.0f)
        {
            data[4] = 0x00; // 0Hz
            data[5] = 0x00;
            data[6] = 0x00;
            data[7] = 0x00;
        }
        else
        {
            data[4] = (time_ms_uint32 >>  0) & 0xFF;
            data[5] = (time_ms_uint32 >>  8) & 0xFF;
            data[6] = (time_ms_uint32 >> 16) & 0xFF;
            data[7] = (time_ms_uint32 >> 24) & 0xFF;
        }

        return canfd_bus_send(this->can_fd, 0x600 + this->device_id, data, 8);
    }
    /*
    */
    int SEENPIN_Motor::seenpin_reset_id(int new_id)
    {
        bool reset_success = false;
        uint8_t data[8] = {0};

        canfd_frame rx_frame;
        // 2f001805 + hz + 0000
        data[0] = 0x2f;
        data[1] = 0x01;
        data[2] = 0x20;
        data[3] = 0x01;

        /* 处理新id的数值 */
        data[4] = (new_id >> 0) & 0xFF;  // 最低字节
        data[5] = (new_id >> 8) & 0xFF;
        data[6] = (new_id >> 16) & 0xFF;
        data[7] = (new_id >> 24) & 0xFF; // 最高字节
        /* 写入 */
        canfd_bus_send(this->can_fd, 0x600 + this->device_id, data, 8);
        /* 读状态 */
        // usleep(20);
        struct timeval start, now;
        gettimeofday(&start, NULL);
        while(1)
        {
            gettimeofday(&now, NULL);
            long elapsed_ms = (now.tv_sec - start.tv_sec) * 1000 + (now.tv_usec - start.tv_usec) / 1000;
            if (elapsed_ms >= 1000)
            {
                reset_success = false;
                break;
            }

            int len = read(this->can_fd, &rx_frame, sizeof(canfd_frame));
            if (len != sizeof(canfd_frame))
            {
                reset_success = false;
            }
            else
            {
                if(rx_frame.data[0] == 0x60)
                {
                    reset_success = true;
                    break;
                }
                else if(rx_frame.data[0] == 0x80)
                {
                    reset_success = false;
                    break;
                }
                else
                {
                    reset_success = false;
                }

            }
        }
        return reset_success;
    }
    void SEENPIN_Motor::seenpin_print_status_info(void)
    {
        if (this->status_ != 0)
        {
            printf("状态位6041二进制: ");
            for (int i = 15; i >= 0; i--)
            {
                printf("%d", (this->status_ >> i) & 1);
            }
            printf("\n");
            for (int i = 0; i < STATUS_ERROR_COUNT; i++)
            {
                if (this->status_ & (1 << i))
                {
                    printf("bit %d 位: %s\n", i, Statusword6041[i]);
                }
            }
        }
    }
    /*****************************************************************************************************************************/
    /*****************************************************************************************************************************/
    /*****************************************************************************************************************************/
    /************************************** EMA Control class        *************************************************************/
    /*****************************************************************************************************************************/
    /*****************************************************************************************************************************/
    /*****************************************************************************************************************************/
    SEENPIN_Control::SEENPIN_Control(int socketcan_fd) : socketcan_fd_(socketcan_fd)
    {
        // 初始化电机映射为空
        motors.clear();
        received_frequency_ = 500.0;
        startReceiverThread(thread_priority_);
    }
    SEENPIN_Control::~SEENPIN_Control()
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

    void SEENPIN_Control::add_motor(int joint_id)
    {
        motors.emplace(joint_id, std::make_shared<SEENPIN_Motor>(socketcan_fd_, joint_id));
    }

    bool SEENPIN_Control::startReceiverThread(int thread_priority)
    {
        // Frame reception is accomplished in a separate, event-driven thread.
        // See also: https://www.thegeekstuff.com/2012/04/create-threads-in-linux/
        // 标记为false，表示接收线程尚未被请求终止。
        // 这个标志将在需要停止线程时被设置为true.
        terminate_receiver_thread_ = false;
        // 使用pthread_create函数创建一个新线程，该线程将执行socketcan_receiver_thread函数
        // receiver_thread_id_用于存储新创建的线程的标识符。
        // 第四个参数是传递给线程函数的参数，这里是当前SocketCAN类的实例指针（this）。
        int rc = pthread_create(&receiver_thread_id_, nullptr, &SEENPIN_Control::seenpin_receiver_thread, this);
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

    void *SEENPIN_Control::seenpin_receiver_thread(void *argv)
    {
        /*
         * The first and only argument to this function
         * is the pointer to the object, which started the thread.
         */
        auto *this_ptr = (SEENPIN_Control *)argv;
        // Holds the set of descriptors, that 'select' shall monitor
        // Buffer to store incoming frame
        // 初始化接收CAN帧的缓冲区
        canfd_frame rx_frame{}; // 使用CAN帧结构体的默认构造函数进行初始化

        // Run until termination signal received
        // std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        this_ptr->receiver_thread_running_ = true; // 标记接收线程正在运行
        std::cout << "[INFO] Receiver thread started, sock_fd_: " << this_ptr->socketcan_fd_ << std::endl;

        // 循环运行，直到接收到终止信号
        while (!this_ptr->terminate_receiver_thread_ && this_ptr != nullptr)
        {
            if(!this_ptr->receiver_thread_running_)
            {
                // std::cout << "[SEENPIN] Receiver thread not started, wait for it to start" << std::endl;
                usleep(100000); // 等待100毫秒，确保接收线程被启动
                continue;
            }
            if (this_ptr->motors.empty()) 
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;  // 空了就等一下再检查
            }
            for (auto m : this_ptr->motors)
            {
                auto start_time = std::chrono::steady_clock::now();
                if(m.second->seenpin_is_enable())
                {
                    if (m.second->seenpin_get_mode() == POSITION_MODE)
                    {
                        m.second->seenpin_set_position();
                    }
                    else if (m.second->seenpin_get_mode() == PVT_MODE)
                    {
                        m.second->seenpin_set_pvt();
                    }
                }
                // 获取缓冲区所有的数据，直到为空
                while (1)
                {
                    int len = read(this_ptr->socketcan_fd_, &rx_frame, sizeof(canfd_frame));
                    if (len != sizeof(canfd_frame))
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

    void SEENPIN_Control::canframeCallback(const canfd_frame &frame)
    {

        // 使用std::lock_guard自动管理mutex_的锁定和解锁，以确保线程安全
        // 当guard对象被创建时，它会自动锁定mutex_；当guard对象被销毁（例如，离开作用域时），它会自动解锁mutex_
        std::lock_guard<std::mutex> guard(mutex_);
        // 更新电机反馈数据
        int can_id;
        float pos, speed, thrust, current;
        uint16_t status;

        // 检查can_id是否存在于motors中，避免segfault
        if (motors.find(frame.can_id - 0x280) != motors.end())
        {
            can_id = frame.can_id - 0x280;
            // std::cout << "280 can len: " << frame.len << std::endl;
            // 解析status, data[0][1]
            status = (frame.data[0] << 0) | (frame.data[1] << 8);
            // 解析位置, data[2]data[3]
            pos = (int16_t)((frame.data[2] << 0) | (frame.data[3] << 8)) * 0.01;
            // 解析速度,data[4][5]
            speed = (int16_t)((frame.data[4] << 0) | (frame.data[5] << 8)) * 0.1;
            // 解析推力,data[6][7]
            thrust = (int16_t)((frame.data[6] << 0) | (frame.data[7] << 8)) * 1.0;

            motors[can_id]->seenpin_update_data(pos, speed, 0.0, thrust);
            motors[can_id]->seenpin_update_error_code(status);
            return; // 未知电机ID，直接返回
        }
        else if (motors.find(frame.can_id - 0x180) != motors.end())
        {
            // std::cout << "180 can len: " << frame.len << std::endl;
            can_id = frame.can_id - 0x180;
            // 解析status, data[0][1]
            status = (frame.data[0] << 0) | (frame.data[1] << 8);
            // 解析位置, data[2]data[3]
            pos = (int16_t)((frame.data[2] << 0) | (frame.data[3] << 8)) * 0.01;
            // 解析速度,data[4][5]
            speed = (int16_t)((frame.data[4] << 0) | (frame.data[5] << 8)) * 0.1;
            // 解析推力,data[6][7]
            thrust = (int16_t)((frame.data[6] << 0) | (frame.data[7] << 8)) * 1.0;
            // 解析电流, data[8][9]
            current = (int16_t)((frame.data[8] << 0) | (frame.data[9] << 8)) * 0.01;

            motors[can_id]->seenpin_update_data(pos, speed, current, thrust);
            motors[can_id]->seenpin_update_error_code(status);
            return;
        }
        else
        {
            // std::cout << "not data frame: " << frame.can_id << std::endl;
            return; // 未知电机ID，直接返回
        }
        return;
    }

};
