#ifndef SEENPIN_PROTOCOL_HPP
#define SEENPIN_PROTOCOL_HPP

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
#include <thread>
#include <mutex>
#include <atomic> 

#include "socketCAN/socketcanunblk.hpp"

// 状态字错误信息
#define STATUS_ERROR_COUNT 13

namespace seenpin
{

    typedef enum
    {
        POSITION_MODE = 0x01,
        FORCE_MODE = 0x02,
        SPEED_MODE = 0x03,
        CURRENT_MODE = 0x04,
        EAZCC_MODE = 0x05, // Electrical Angle Zero Calibration Control Mode
        OPENLOOP_FOC_MODE = 0x06,
        PVT_MODE = 0x07,
    } ControlMode;

    typedef struct
    {
        uint16_t status;
        int32_t position;
        int32_t speed;
        int32_t thrust;
        int32_t current;
    } CurrentData;

    typedef struct
    {
        float position;
        float speed;
        float thrust;
        float kp;
        float kd;
    } PVT_CMD;

    class SEENPIN_Motor
    {
    public:
        SEENPIN_Motor(uint8_t can_fd, uint8_t device_id);
        ~SEENPIN_Motor();
        bool seenpin_is_enable(){ return this->is_enable_;};

        bool seenpin_is_fault(){ return this->status_ != 0 ;};    // 检查电机是否故障
        int seenpin_set_position(float target_position, float velocity);
        int seenpin_set_speed(float target_speed);
        int seenpin_set_current(float target_current);
        int seenpin_set_force(float target_force);
        int seenpin_set_pvt(float v_f32_kp, float v_f32_kd, float v_f32_q, float v_f32_dq, float v_f32_force);
        int seenpin_set_heartbeat(float time_ms); /* 心跳字的间隔, 单位: ms 最小是1ms，输入的数小于1, 则关闭心跳*/
        int seenpin_set_reporting(float time_ms); /* 报告字的间隔, 单位: ms 最小是1ms，输入的数小于1, 则关闭报告*/

        int seenpin_reset_id(int new_id);
        /* set command with saved command */
        int seenpin_set_position();
        int seenpin_set_speed();
        int seenpin_set_current();
        int seenpin_set_force();
        int seenpin_set_pvt();


        int seenpin_set_mode(ControlMode mode)
        {
            this->control_mode_ = mode;
            return 0;
        };
        int seenpin_enable_motor(void);
        int seenpin_disable_motor(void);

        void seenpin_print_status_info(void);

        float seenpin_get_position(void) { return this->position_; };
        float seenpin_get_velocity(void) { return this->speed_; };
        float seenpin_get_current(void) { return this->current_; };
        float seenpin_get_force(void) { return this->force_; };
        uint8_t seenpin_get_mode(void) { return this->control_mode_; };
        void seenpin_update_data(float pos, float speed, float current, float force)
        {
            this->position_ = pos;
            this->speed_ = speed;
            this->current_ = current;
            this->force_ = force;
            // std::cout << "seenpin_update_data: pos=" << pos << ", speed=" << speed << ", current=" << current << ", force=" << force << std::endl;
        }
        void seenpin_update_error_code(uint16_t status) { this->status_ = status; };

    private:
        void save_pvt_cmd(float position, float speed, float thrust, float kp, float kd)
        {
            this->pvt_cmd_.position = position;
            this->pvt_cmd_.speed = speed;
            this->pvt_cmd_.thrust = thrust;
            this->pvt_cmd_.kp = kp;
            this->pvt_cmd_.kd = kd;
        }
        void save_position_cmd(float position, float velocity)
        {
            this->pvt_cmd_.position = position;
            this->pvt_cmd_.speed = velocity;
        }
        void save_speed_cmd(float speed)
        {
            this->pvt_cmd_.speed = speed;
        }
        void save_thrust_cmd(float thrust)
        {
            this->pvt_cmd_.thrust = thrust;
        }

    private:
        int kpkd_float_to_fixed_fast(float kpkd_float, int16_t *kpkd_int, uint8_t *kpkd_a);
        void float2fixed_round_b4(float f, int16_t *val, uint8_t *b);

        uint8_t can_fd;
        uint8_t device_id;
        float position_;
        float speed_;
        float current_;
        float force_;
        uint16_t status_;
        uint8_t control_mode_;
        bool is_enable_ = false;

    public:
        PVT_CMD pvt_cmd_;
    };

    class SEENPIN_Control
    {
    public:
        SEENPIN_Control(int socketcan_fd);
        ~SEENPIN_Control();
        void add_motor(int joint_id);

        std::unordered_map<int, std::shared_ptr<SEENPIN_Motor>> motors; /* 电机ID-电机对象映射 */
        std::shared_ptr<SEENPIN_Motor> get_motor(int joint_id){return motors[joint_id];};
        int socketcan_fd_;
        /* receive thread setting */
        float received_frequency_ = 500.0; /* 接收线程运行频率，单位：Hz */
        int thread_priority_ = 93;
        std::atomic<bool> terminate_receiver_thread_ = false;
        bool receiver_thread_running_ = false;
        pthread_t receiver_thread_id_{};
        void canframeCallback(const canfd_frame &frame);
        bool startReceiverThread(int thread_priority);
        void start_receiver_thread(){receiver_thread_running_ = true;}
        void stop_receiver_thread(){receiver_thread_running_ = false;}
        static void *seenpin_receiver_thread(void *argv);

        mutable std::mutex mutex_;
    };

} // namespace seenpin
#endif // MOTOR_CONTROL_H
