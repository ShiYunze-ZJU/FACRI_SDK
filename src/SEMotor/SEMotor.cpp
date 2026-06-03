#include "SEMotor/SEMotor.h"
#include "error.h"
#include <string.h>

namespace semotor
{


/////////////////////////////底层函数////////////////////////////////
float uint_to_float(int x_int, float x_min, float x_max, int bits) 
{
     /// converts unsigned int to float, given range and number of bits /// 
     float span = x_max - x_min; float offset = x_min; 
     return ((float)x_int)*span/((float)((1<<bits)-1)) + offset; 
} 

//float转uint
unsigned int float_to_uint(float x, float x_min, float x_max, int bits)
{
    /// Converts a float to an unsigned int, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return ((x-offset)*(float)((unsigned int)(1<<bits)-1)/span);
}

int Motor::semotor_enable_motor()
{
    struct can_frame send_frame;

    send_frame.data[0] = 0x80;
    send_frame.data[1] = 0xFF;
    send_frame.data[2] = 0xFF;
    send_frame.data[3] = 0xFF;
    send_frame.data[4] = 0xFF;
    send_frame.data[5] = 0xFF;
    send_frame.data[6] = 0xFF;
    send_frame.data[7] = 0xFC;
    send_frame.can_id = _can_id;
    send_frame.can_dlc = 8;
    if (write(_socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        return 0;
    }
    else
    {
        _is_enable = true;
        return 1;
    }
}
int Motor::semotor_disable_motor()
{
    struct can_frame send_frame;
    send_frame.data[0] = 0x80;
    send_frame.data[1] = 0xFF;
    send_frame.data[2] = 0xFF;
    send_frame.data[3] = 0xFF;
    send_frame.data[4] = 0xFF;
    send_frame.data[5] = 0xFF;
    send_frame.data[6] = 0xFF;
    send_frame.data[7] = 0xFD;
    send_frame.can_id = _can_id;
    send_frame.can_dlc = 8;
    if (write(_socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        return 0;
    }
    else
    {
        _is_enable = false;
        return 1;
    }
}

int Motor::semotor_set_motor_zero()
{
    /* 执行该函数后，电机位置会重置为0 */
    struct can_frame send_frame;
    send_frame.data[0] = 0x80;
    send_frame.data[1] = 0xFF;
    send_frame.data[2] = 0xFF;
    send_frame.data[3] = 0xFF;
    send_frame.data[4] = 0xFF;
    send_frame.data[5] = 0xFF;
    send_frame.data[6] = 0xFF;
    send_frame.data[7] = 0xFE;
    send_frame.can_id = _can_id;
    send_frame.can_dlc = 8;
    if (write(_socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        return 0;
    }
    else
    {
        usleep(200000);
        float2bag(1, 1, MOTOR_OW_Save_Patemeter, _can_id);  // 保存参数 写入flash;
        return 1;
    }
}

int Motor::semotor_position_correction()
{
    struct can_frame send_frame;
    send_frame.data[0] = 0x80;
    send_frame.data[1] = 0xFF;
    send_frame.data[2] = 0xFF;
    send_frame.data[3] = 0xFF;
    send_frame.data[4] = 0xFF;
    send_frame.data[5] = 0xFF;
    send_frame.data[6] = 0xFF;
    send_frame.data[7] = 0xF7;
    send_frame.can_id = _can_id;
    send_frame.can_dlc = 8;

    if (write(_socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        return 0;
    }
    else
    {
        return 1;
    }
}

int Motor::semotor_absolute_position_correct()
{
    struct can_frame send_frame;
    send_frame.data[0] = 0x80;
    send_frame.data[1] = 0xFF;
    send_frame.data[2] = 0xFF;
    send_frame.data[3] = 0xFF;
    send_frame.data[4] = 0xFF;
    send_frame.data[5] = 0xFF;
    send_frame.data[6] = 0xFF;
    send_frame.data[7] = 0xF6;
    send_frame.can_id = _can_id; 
    send_frame.can_dlc = 8;
    if (write(_socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        return 0;
    }
    else
    {
        return 1;
    }
}   
int Motor::semotor_clear_error()
{
    struct can_frame send_frame;
    send_frame.data[0] = 0x80;
    send_frame.data[1] = 0xFF;
    send_frame.data[2] = 0xFF;
    send_frame.data[3] = 0xFF;
    send_frame.data[4] = 0xFF;
    send_frame.data[5] = 0xFF;
    send_frame.data[6] = 0xFF;
    send_frame.data[7] = 0xF4;
    send_frame.can_id = _can_id;
    send_frame.can_dlc = 8;
    if (write(_socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        return 0;
    }
    else
    {
        return 1;
    }
}


int Motor::semotor_set_pvt_cmd(float position, float speed, float thrust, float kp, float kd)
{
    struct can_frame send_frame;
    _cmd._position = position;
    _cmd._speed = speed;
    _cmd._thrust = thrust;
    _cmd._kp = kp;
    _cmd._kd = kd;
    uint16_t p_int = float_to_uint(position, P_MIN, P_MAX, 15);    //期望角度   单位：弧度
    uint16_t v_int = float_to_uint(speed, V_MIN, V_MAX, 12);       //期望角速度 单位：弧度每秒
    uint16_t kp_int = float_to_uint(kp, KP_MIN, KP_MAX, 12);       //刚度系数
    uint16_t kd_int = float_to_uint(kd, KD_MIN, KD_MAX, 12);       //阻尼系数
    uint16_t t_int = float_to_uint(thrust, T_MIN, T_MAX, 12);      //扭矩前馈   单位：牛米
    send_frame.data[0] = (uint8_t)(p_int >> 8 & 0x7f);
    send_frame.data[1] = (uint8_t)(p_int & 0xFF);
    send_frame.data[2] = (uint8_t)(v_int >> 4);
    send_frame.data[3] = (uint8_t)(((v_int & 0xF) << 4) | (kp_int >> 8));
    send_frame.data[4] = (uint8_t)(kp_int & 0xFF);
    send_frame.data[5] = (uint8_t)(kd_int >> 4);
    send_frame.data[6] = (uint8_t)(((kd_int & 0xF) << 4) | (t_int >> 8));
    send_frame.data[7] = (uint8_t)(t_int & 0xff);


    send_frame.can_id = _can_id;
    send_frame.can_dlc = 8;
    if (write(_socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        return 0;
    }
    else
    {
        return 1;
    }
}


int Motor::semotor_set_pvt_cmd()
{
    struct can_frame send_frame;
    float position = _cmd._position;
    float speed = _cmd._speed;
    float thrust = _cmd._thrust;
    float kp = _cmd._kp;
    float kd = _cmd._kd;
    uint16_t p_int = float_to_uint(_cmd._position, P_MIN, P_MAX, 15);    //期望角度   单位：弧度
    uint16_t v_int = float_to_uint(speed, V_MIN, V_MAX, 12);       //期望角速度 单位：弧度每秒
    uint16_t kp_int = float_to_uint(kp, KP_MIN, KP_MAX, 12);       //刚度系数
    uint16_t kd_int = float_to_uint(kd, KD_MIN, KD_MAX, 12);       //阻尼系数
    uint16_t t_int = float_to_uint(thrust, T_MIN, T_MAX, 12);      //扭矩前馈   单位：牛米
    send_frame.data[0] = (uint8_t)(p_int >> 8 & 0x7f);
    send_frame.data[1] = (uint8_t)(p_int & 0xFF);
    send_frame.data[2] = (uint8_t)(v_int >> 4);
    send_frame.data[3] = (uint8_t)(((v_int & 0xF) << 4) | (kp_int >> 8));
    send_frame.data[4] = (uint8_t)(kp_int & 0xFF);
    send_frame.data[5] = (uint8_t)(kd_int >> 4);
    send_frame.data[6] = (uint8_t)(((kd_int & 0xF) << 4) | (t_int >> 8));
    send_frame.data[7] = (uint8_t)(t_int & 0xff);


    send_frame.can_id = _can_id;
    send_frame.can_dlc = 8;
    if (write(_socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        return 0;
    }
    else
    {
        return 1;
    }
}
int Motor::semotor_set_position(float position, float kp, float kd, float vkp, float vki)
{
    struct can_frame send_frame;
    uint16_t p_int = float_to_uint(position, P_MIN, P_MAX, 15); 
    uint16_t kvp_int = float_to_uint(kp, KP_MIN, KP_MAX, 12);       //位置环Kp
    uint16_t kp_int = float_to_uint(vkp, KP_MIN, KP_MAX, 12);        //速度环Kp
    uint16_t kd_int = float_to_uint(kd, KD_MIN, KD_MAX, 12);        //位置环Kd
    uint16_t kvi_int = float_to_uint(vki, KI_MIN, KI_MAX, 12);       //速度环Ki
    send_frame.data[0] = (uint8_t)(p_int >> 8 & 0x7f);
    send_frame.data[1] = (uint8_t)(p_int & 0xFF);
    send_frame.data[2] = (uint8_t)(kvp_int >> 4);
    send_frame.data[3] = (uint8_t)(((kvp_int & 0xF) << 4) | (kp_int >> 8));
    send_frame.data[4] = (uint8_t)(kp_int & 0xFF);
    send_frame.data[5] = (uint8_t)(kd_int >> 4);
    send_frame.data[6] = (uint8_t)(((kd_int & 0xF) << 4) | (kvi_int >> 8));
    send_frame.data[7] = (uint8_t)(kvi_int & 0xff);

    send_frame.can_id = _can_id;
    if (write(_socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        return 0;
    }
    else
    {
        return 1;
    }
}
int Motor::semotor_set_speed(float speed)
{
    
}

int Motor::semotor_set_control_mode(int mode)
{
    _control_mode = mode;
    float parameter = mode;
    float2bag(parameter, 1, MOTOR_WR_CONTROL_MODE, _can_id);
    return 0;
}

// int Motor::semotor_query_status()
// {
//     float parameter = 0.0f;
//     float2bag(parameter, 0, MOTOR_OR_STATUS, _can_id);
//     return 0;
// }


////////////////////////////用户使用函数//////////////////////////////////////
/** 读写电机参数 
 *  @param parameter   设置的参数值，读时设置为0
 *  @param RW          读写：置0读，置1写
 *  @param type        参数类型，头文件中定义如：MOTOR_OR_temperature 读取电机温度
 *  @param id          电机的ID号
 *  @note
 */  
void Motor::float2bag(float parameter, uint8_t RW, uint8_t type, uint8_t id)
{
    struct can_frame send_frame;
    unsigned char *pdata = (unsigned char *)&parameter;
    uint8_t temp[8] = {0x80,*pdata++,*pdata++,*pdata++,*pdata++,RW,type,0xEC};//小端模式
    send_frame.data[0] = temp[0];
    send_frame.data[1] = temp[1];
    send_frame.data[2] = temp[2];
    send_frame.data[3] = temp[3];
    send_frame.data[4] = temp[4];
    send_frame.data[5] = temp[5];
    send_frame.data[6] = temp[6];
    send_frame.data[7] = temp[7];
    send_frame.can_id = id;
    send_frame.can_dlc = 8;
    write(_socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame);
    
}
/** //CAN数据解包 
 */  
float unpack_cmd(uint8_t *data) 
{
	if((data[0]&0x80) && data[5]&0x7f){	//float2bag读写参数后，电机返回数据包解包
		uint8_t type = data[5]; //电机返回的是哪个参数
		unionFloat canRecev;
		canRecev.uValue[0] = data[1]; //canRecev.fValue中为返回的对应参数的值
		canRecev.uValue[1] = data[2];
		canRecev.uValue[2] = data[3];
		canRecev.uValue[3] = data[4];
		//motor error.uValue[0] = controller.motor error register2>>8;
		//motor error.uValue[1] = controller.motor error register2;
		//motor error.uValue[2] = controller.motor error register1>>8;
		//motor error.uValue[3] = controller.motor error register1;
		//return value = motor error.fValue,
		// uint8_t temp[13];
		// sprintf(temp,"d:%.2f,t:%d",canRecev.fValue,type); // float 到 char
		// HAL_UART_Transmit(&huart1,(uint8_t *)temp,12,1000);
	}
	else{	//set_motor_para_bt设置参数后，电机返回数据包解包
		uint16_t id = data[0] & 0x0f;                                    //接收到的id
		uint16_t p_int = (data[1]<<8)|data[2]; 
		uint16_t v_int = (data[3]<<4)|(data[4]>>4); 
		uint16_t i_int = ((data[4]&0xF)<<8)|data[5]; 
		/// convert uints to floats /// 
		float p = uint_to_float(p_int, P_MIN, P_MAX, 16);                //返回的电机角度
		float v = uint_to_float(v_int, V_MIN, V_MAX, 12);                //返回的电机角速度 
		float t = uint_to_float(i_int, -T_MAX, T_MAX, 12);               //返回的电机扭矩 
	}
}

int Motor::reset_canid(int new_id)
{
    struct can_frame send_frame, rx_frame;
    
    send_frame.data[0] = 0x80;
    send_frame.data[1] = 0xFF;
    send_frame.data[2] = 0xFF;
    send_frame.data[3] = 0xFF;
    send_frame.data[4] = 0xFF;
    send_frame.data[5] = 0xFF;
    send_frame.data[6] = 0xFF;
    send_frame.data[7] = 0xF9;
    send_frame.can_id = new_id; 
    send_frame.can_dlc = 8;
    if(write(_socketcan_fd, &send_frame, sizeof(send_frame)) != sizeof(send_frame))
    {
        return 0;
    }
    else
    {
        usleep(10);
        float2bag(new_id, 1, MOTOR_WR_CAN_ID, _can_id);  // 写入CAN ID
        usleep(20000);  // 等待20ms，确保参数写入完成，再次写入flash
        save_parameter2flash(new_id);
        return 1;
    }
    
}   


int Motor::save_parameter2flash(int id)
{
    float2bag(1, 1, MOTOR_OW_Save_Patemeter, id);  // 保存参数 写入flash
}

////////////////////////////用户使用函数//////////////////////////////////////


/*****************************************************************************************************************************/
/*****************************************************************************************************************************/
/*****************************************************************************************************************************/
/************************************** SE Motor Control class *************************************************************/
/*****************************************************************************************************************************/
/*****************************************************************************************************************************/
/*****************************************************************************************************************************/

SEMotor_Control::SEMotor_Control(int socketcan_fd) : socketcan_fd_(socketcan_fd)
{
    // 初始化电机映射为空
    motors.clear();
    received_frequency_ = 500.0;
    startReceiverThread(thread_priority_);
}
SEMotor_Control::~SEMotor_Control()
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

void SEMotor_Control::add_motor(int joint_id)
{
    motors.emplace(joint_id, std::make_shared<Motor>(socketcan_fd_, joint_id));
}

std::vector<int> SEMotor_Control::query_canid(void)
{
    this->stop_receiver_thread(); // 关闭接收线程，避免接收数据
    usleep(1000000); // 等待100毫秒，确保接收线程被启动
    struct can_frame send_frame, receive_frame;
    float parameter = 0.0f;
    unsigned char *pdata = (unsigned char *)&parameter;
    std::vector<int> can_ids;
    uint8_t temp[8] = {0x80, *pdata++, *pdata++, *pdata++, *pdata++, 0, MOTOR_WR_CAN_REPLY_ID, 0xEC};//小端模式
    send_frame.data[0] = temp[0];
    send_frame.data[1] = temp[1];
    send_frame.data[2] = temp[2];
    send_frame.data[3] = temp[3];
    send_frame.data[4] = temp[4];
    send_frame.data[5] = temp[5];
    send_frame.data[6] = temp[6];
    send_frame.data[7] = temp[7];
    send_frame.can_id = 0;
    send_frame.can_dlc = 8;
    for(int i = 1; i < 16; i++)
    {        

        send_frame.can_id = i;
        write(socketcan_fd_, &send_frame, sizeof(send_frame));     
        usleep(20000); // 等待20毫秒，确保数据发送完成
        int len = read(socketcan_fd_, &receive_frame, CAN_MTU);
        if (len != CAN_MTU)
        {
            // std::cout << "read error: " << errno << " " << strerror(errno) << std::endl;
            continue;
        }
        /* 80 代表指令， 6 代表数据长度为6 */
        if((receive_frame.data[0]&0x80) && (receive_frame.data[5] & MOTOR_WR_CAN_REPLY_ID) && receive_frame.can_dlc == 6)
        {
            uint16_t id = receive_frame.data[0] & 0x0f;
            if(std::find(can_ids.begin(), can_ids.end(), id) == can_ids.end())
            {
                can_ids.push_back(id);
            }
        }
    }
    
    std::cout << std::endl;
    this->start_receiver_thread(); // 开启接收线程，继续接收数据
    return can_ids;
}


bool SEMotor_Control::startReceiverThread(int thread_priority)
{
    // Frame reception is accomplished in a separate, event-driven thread.
    // See also: https://www.thegeekstuff.com/2012/04/create-threads-in-linux/
    // 标记为false，表示接收线程尚未被请求终止。
    // 这个标志将在需要停止线程时被设置为true.
    terminate_receiver_thread_ = false;
    // 使用pthread_create函数创建一个新线程，该线程将执行socketcan_receiver_thread函数
    // receiver_thread_id_用于存储新创建的线程的标识符。
    // 第四个参数是传递给线程函数的参数，这里是当前SocketCAN类的实例指针（this）。
    int rc = pthread_create(&receiver_thread_id_, nullptr, &SEMotor_Control::ema_receiver_thread, this);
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
        std::cout << "[SEMotor] Failed to set real-time scheduling policy (SCHED_FIFO). " << std::endl;
        std::cout << "[SEMotor] This is normal when running without root privileges. " << std::endl;
        std::cout << "[SEMotor] Fallback to SCHED_OTHER (default scheduler)." << std::endl;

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

void *SEMotor_Control::ema_receiver_thread(void *argv)
{
    /*
        * The first and only argument to this function
        * is the pointer to the object, which started the thread.
        */
    auto *this_ptr = (SEMotor_Control *)argv;
    // Holds the set of descriptors, that 'select' shall monitor
    // Buffer to store incoming frame
    // 初始化接收CAN帧的缓冲区
    can_frame rx_frame{}; // 使用CAN帧结构体的默认构造函数进行初始化

    this_ptr->receiver_thread_running_ = true; // 标记接收线程正在运行
    // Run until termination signal received
    // std::this_thread::sleep_for(std::chrono::milliseconds(10));
    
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
        if (this_ptr->motors.empty())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue; // 空了就等一下再检查
        }
        for (auto m : this_ptr->motors)
        {
            auto start_time = std::chrono::steady_clock::now();
            if (m.second->semotor_is_enable())
            {
                if (m.second->semotor_get_control_mode() == MODE_MIT)
                {
                    m.second->semotor_set_pvt_cmd();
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

void SEMotor_Control::canframeCallback(const can_frame &frame)
{
    // 使用std::lock_guard自动管理mutex_的锁定和解锁，以确保线程安全
    // 当guard对象被创建时，它会自动锁定mutex_；当guard对象被销毁（例如，离开作用域时），它会自动解锁mutex_
    std::lock_guard<std::mutex> guard(mutex_);

    unsigned int can_id, mesg_type, error_code;
    float pos_degree, vel_rpm, torque_nm, motor_temp, mos_temp;


    if((frame.data[0]&0x80) && frame.data[5]&0x7f)  // 电机返回数据包，查询参数
    {	//float2bag读写参数后，电机返回数据包解包
        // std::cout << "[INFO] query data" << std::endl;
        uint16_t id = frame.data[0] & 0x0f;    //接收到的id
        bool is_fault = (frame.data[0] & 0x40);    //是否有故障发生
        bool motor_enable = (frame.data[0] & 0x10); //是否使能电机
        uint8_t type = frame.data[5]; //电机返回的是哪个参数

        unionFloat canRecev;
        canRecev.uValue[0] = frame.data[1]; //canRecev.fValue中为返回的对应参数的值
        canRecev.uValue[1] = frame.data[2];
        canRecev.uValue[2] = frame.data[3];
        canRecev.uValue[3] = frame.data[4];
        switch(type)
        {
            case MOTOR_OR_Vbus:
                motors[id]->set_feedback_status_voltage_v(canRecev.fValue);
                break;
            case MOTOR_OR_temperature:
                motors[id]->set_feedback_status_temperature(canRecev.fValue);
                break;
            default:
                break;
        }
        if (motors.find(id) != motors.end())
        {
            motors[id]->set_feedback_status_is_fault(is_fault);
            motors[id]->set_feedback_status_is_enable(motor_enable);
        }

        //motor error.uValue[1] = controller.motor error register2;
        //motor error.uValue[2] = controller.motor error register1>>8;
        //motor error.uValue[3] = controller.motor error register1;
        //return value = motor error.fValue,
        // uint8_t temp[13];
        // sprintf(temp,"d:%.2f,t:%d",canRecev.fValue,type); // float 到 char
        // HAL_UART_Transmit(&huart1,(uint8_t *)temp,12,1000);
    }
    else
    {	//set_motor_para_bt设置参数后，电机返回数据包解包
        uint16_t id = frame.data[0] & 0x0f;                                    //接收到的id
        bool is_fault = (frame.data[0] & 0x40);    //是否有故障发生
        bool motor_enable = (frame.data[0] & 0x10); //是否使能电机
        uint16_t p_int = (frame.data[1]<<8)|frame.data[2]; 
        uint16_t v_int = (frame.data[3]<<4)|(frame.data[4]>>4); 
        uint16_t i_int = ((frame.data[4]&0xF)<<8)|frame.data[5]; 
        /// convert uints to floats /// 
        float p = uint_to_float(p_int, P_MIN, P_MAX, 16);                //返回的电机角度
        float v = uint_to_float(v_int, V_MIN, V_MAX, 12);                //返回的电机角速度 
        float t = uint_to_float(i_int, -T_MAX, T_MAX, 12);               //返回的电机扭矩 
        if (motors.find(id) != motors.end())
        {
            motors[id]->set_feedback_status_is_fault(is_fault);
            motors[id]->set_feedback_status_is_enable(motor_enable);
            motors[id]->set_feadback_data(p, v, t);
        }
        
        // std::cout << "is_fault: " << is_fault << std::endl;
        // std::cout << "motor_enable: " << motor_enable << std::endl;
        // std::cout << "[INFO] id: " << id << ", p: " << p << ", v: " << v << ", t: " << t << std::endl;
    }
    
    return;
}
}