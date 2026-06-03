#include "DAMIAO/DAMIAO_protocol.hpp"
#include <signal.h>
#include <iostream>

namespace damiao
{    
     
Limit_param limit_param[Num_Of_Motor]=
{
        {12.5, 30, 10 }, // DM4310
        {12.5, 50, 10 }, // DM4310_48V
        {12.5, 10, 28 },  // DM4340
        {12.5, 10, 28 }, // DM4340_48V
        {12.5, 45, 12 }, // DM6006
        {12.5, 45, 20 }, // DM8006
        {12.5, 45, 54 }, // DM8009
        {12.5,25,  200}, // DM10010L
        {12.5,20, 200},  // DM10010
        {12.5,280,1},    // DMH3510
        {12.5,45,10},    // DMH6215
        {12.5,45,10}     // DMG6220
};
            
Motor::Motor(DM_Motor_Type motor_type, Control_Mode ctrl_mode,uint16_t can_id, uint16_t master_id)
        :  Motor_Type(motor_type),mode(ctrl_mode),Master_id(master_id), Can_id(can_id)
{
    this->limit_param = damiao::limit_param[motor_type];
}

Motor::Motor(DM_Motor_Type motor_type, uint16_t can_fd, uint16_t can_id):Motor_Type(motor_type), socketcan_fd_(can_fd), Can_id(can_id)
{
     this->limit_param = damiao::limit_param[motor_type];
}

void Motor::receive_data(float q, float dq, float tau, float motor_temp, float mos_temp)
{
    this->state_q = q;
    this->state_dq = dq;
    this->state_tau = tau;
    this->motor_temp = motor_temp;
    this->mos_temp = mos_temp;
}

void Motor::enable_device()
{
    can_frame frame{};
    frame.can_id = GetCanId()+GetMotorMode();
    frame.can_dlc = 8;

    frame.data[0] = 0xff;
    frame.data[1]=  0xff;
    frame.data[2] = 0xff;
    frame.data[3] = 0xff;
    frame.data[4] = 0xff;
    frame.data[5]=  0xff;
    frame.data[6] = 0xff;
    frame.data[7] = 0xFC;     
    for(int j=0;j<5;j++)
    {
         //2025年12月12日: data[7]为0xFC为使能，0xFD为失能。
        ::write(socketcan_fd_, &frame, sizeof(frame));
        usleep(2000);
    }

}

void Motor::disable_device()
{
    can_frame frame{};
    frame.can_id = GetCanId()+GetMotorMode();
    frame.can_dlc = 8;

    frame.data[0] = 0xff;
    frame.data[1]=  0xff;
    frame.data[2] = 0xff;
    frame.data[3] = 0xff;
    frame.data[4] = 0xff;
    frame.data[5]=  0xff;
    frame.data[6] = 0xff;
    frame.data[7] = 0xFD;     
    for(int j=0;j<5;j++)
    {
        ::write(socketcan_fd_, &frame, sizeof(frame));
        usleep(2000);
    }
}
void Motor::receive_error_code(u_int16_t error_code)
{
    this->error_code = error_code;    
}

void Motor::set_param(int key, float value)
{
    ValueType v{};
    v.value.floatValue = value;
    v.isFloat = true;
    param_map[key] = v;
}

void Motor::set_param(int key, uint32_t value)
{
    ValueType v{};
    v.value.uint32Value = value;
    v.isFloat = false;
    param_map[key] = v;
}

float Motor::get_param_as_float(int key) const
{
    auto it = param_map.find(key);
    if (it != param_map.end())
    {
        if (it->second.isFloat)
        {
            return it->second.value.floatValue;
        }
        else
        {
            return 0;
        }
    }
    return 0;
}

uint32_t Motor::get_param_as_uint32(int key) const 
{
    auto it = param_map.find(key);
    if (it != param_map.end()) {
        if (!it->second.isFloat) {
            return it->second.value.uint32Value;
        }
        else
        {
            return 0;
        }
    }
    return 0;
}

bool Motor::is_have_param(int key) const
{
    return param_map.find(key) != param_map.end();
}


/* 构造函数，不使用damiao_socket_can 的open，socket_fd标识符在外部处理 */
Motor_Control::Motor_Control(int socketcan_fd)
{
    thread_priority_ = 95;
    /* 设置socket_fd, 设置接收线程优先级，设置接受线程调用的回调函数，启动接受线程 */
    socketcan_fd_ = socketcan_fd;
    startReceiverThread(thread_priority_);
    
}


/******一个can，一个Motor_Control**********************/
Motor_Control::Motor_Control(std::string bus_name, int *sock_fd, std::unordered_map<uint16_t, DmActData>* data_ptr)
    :  data_ptr_(data_ptr) 
{
    for (auto it = data_ptr_->begin(); it != data_ptr_->end(); ++it) 
    {//遍历该bus下的所有电机
     std::shared_ptr<Motor> motor = std::make_shared<Motor>(it->second.motorType, it->second.mode, it->second.can_id, it->second.mst_id);
     addMotor(motor);
    }
    thread_priority_ = 95;

    socketcan_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);//socket() 函数返回一个 socketcan 的句柄，后续的操作都是基于这个句柄的。
    if (socketcan_fd_ == -1)
    {
        //ROS_ERROR("Error: Unable to create a CAN socket");
        std::cerr << "[ERROR] Error: Unable to create a CAN socket" << std::endl;
    }
    else
    {
        std::cout << "[INFO] SocketCAN " << socketcan_fd_ << " created successfully" << std::endl;
    }
    startReceiverThread(thread_priority_);

}



Motor_Control::~Motor_Control()
{   
    disable_all();//使能该接口下的所有电机
    terminate_receiver_thread_ = true;
    pthread_join(receiver_thread_id_, nullptr);
    
    if (socketcan_fd_ >= 0) 
    {  // 只有有效才关闭
        close(socketcan_fd_);
        socketcan_fd_ = -1;    // 关闭后立刻置为 -1，防止重复关闭
    }
}

/**
 * @brief add motor to class 添加电机
 * @param DM_Motor : motor object 电机对象
 */
void Motor_Control::addMotor(std::shared_ptr<Motor> DM_Motor)
{
    motors.insert({DM_Motor->GetCanId(), DM_Motor});
    motors.insert({DM_Motor->GetMasterId(), DM_Motor});
}

/*2025年12月12日：使能电机*/
void Motor_Control::enable_all()
{
    for(auto& it : motors)
    {   
       for(int j=0;j<5;j++)
       {
        control_cmd(it.second->GetCanId()+it.second->GetMotorMode(), 0xFC);
        usleep(2000);
       }
    }
}

void Motor_Control::enable_device(int can_id)
{
    std::shared_ptr<Motor> DM_Motor = motors[can_id];
    for(int j=0;j<5;j++)
    {
        control_cmd(DM_Motor->GetCanId()+DM_Motor->GetMotorMode(), 0xFC);
        usleep(2000);
    }

}

void Motor_Control::disable_device(int can_id)
{
    std::shared_ptr<Motor> DM_Motor = motors[can_id];
    for(int j=0;j<5;j++)
    {
        control_cmd(DM_Motor->GetCanId()+DM_Motor->GetMotorMode(), 0xFD);
        usleep(2000);
    }
}
/*2025年12月12日：使能电机*/
void Motor_Control::disable_all()
{
    for(auto& it : motors)
    {   
        for(int j=0;j<5;j++)
        {
         control_cmd(it.second->GetCanId()+it.second->GetMotorMode(), 0xFD);
         usleep(2000);
        }
    }  
}

/*
* @description: read motor register param 读取电机内部寄存器参数，具体寄存器列表请参考达妙的手册
* @param DM_Motor: motor object 电机对象
* @param RID: register id 寄存器ID  example: damiao::UV_Value
* @return: motor param 电机参数 如果没查询到返回的参数为0
*/
float Motor_Control::read_motor_param(Motor &DM_Motor,uint8_t RID)
{
    read_write_save=true;//发送读参数命令，返回的数据和常规返回的不一样，需要单独处理
    uint16_t id = DM_Motor.GetCanId();
    uint8_t id_low = id & 0xff;
    uint8_t id_high = (id >> 8) & 0xff;
    can_frame frame{};
    frame.can_id = 0x7FF;
    frame.can_dlc = 8;

    frame.data[0] = id_low;
    frame.data[1]=  id_high;
    frame.data[2] = 0x33;
    frame.data[3] = RID;
    frame.data[4] = 0x00;
    frame.data[5]=  0x00;
    frame.data[6] = 0x00;
    frame.data[7] = 0x00;
    ::write(socketcan_fd_, &frame, sizeof(frame));
    return 0;
}

/*
    * @description: 修改电机id
    * @param DM_Motor: motor object 电机对象
    * @param new_id: new motor id 新的电机id
    * 
    * 不成功
    */

void Motor_Control::change_motor_id(uint16_t old_id, uint16_t new_id)
{
    auto it = motors.find(old_id);
    if (it != motors.end()) 
    {
        std::shared_ptr<Motor> DM_Motor = it->second;
        uint16_t id = DM_Motor->GetCanId();
        Control_Mode mode=DM_Motor->GetMotorMode();
        control_cmd(id+mode, 0xFD);//失能
        usleep(10000);
        read_write_save=true;//发送保存参数命令，返回的数据和常规返回的不一样，需要单独处理

        uint8_t id_low = new_id & 0xff;
        uint8_t id_high = (new_id >> 8) & 0xff;

        can_frame frame{};
        frame.can_id = 0x7FF;
        frame.can_dlc = 8;

        frame.data[0] = id_low;
        frame.data[1]=  id_high;
        frame.data[2] = 0xAA;
        frame.data[3] = 0x01;
        frame.data[4] = 0x00;
        frame.data[5]=  0x00;
        frame.data[6] = 0x00;
        frame.data[7] = 0x00;
        ::write(socketcan_fd_, &frame, sizeof(frame));
        usleep(100000);
        std::cout << "change motor id success from " << old_id << " to " << new_id << std::endl;
    }
}

/*
    * @description: save all param to motor flash 保存电机的所有参数到flash里面
    * @param DM_Motor: motor object 电机对象
    * 电机默认参数不会写到flash里面，需要进行写操作
    */
void Motor_Control::save_motor_param(Motor &DM_Motor)
{
    uint16_t id = DM_Motor.GetCanId();
    Control_Mode mode=DM_Motor.GetMotorMode();
    control_cmd(id+mode, 0xFD);//失能
    usleep(10000);
    read_write_save=true;//发送保存参数命令，返回的数据和常规返回的不一样，需要单独处理

    uint8_t id_low = id & 0xff;
    uint8_t id_high = (id >> 8) & 0xff;

    can_frame frame{};
    frame.can_id = 0x7FF;
    frame.can_dlc = 8;

    frame.data[0] = id_low;
    frame.data[1]=  id_high;
    frame.data[2] = 0xAA;
    frame.data[3] = 0x01;
    frame.data[4] = 0x00;
    frame.data[5]=  0x00;
    frame.data[6] = 0x00;
    frame.data[7] = 0x00;
    ::write(socketcan_fd_, &frame, sizeof(frame));
    usleep(100000);
}

//读电机反馈命令
void Motor_Control::refresh_motor_status(Motor& motor)
{
    uint8_t can_low = motor.GetCanId() & 0xff; // id low 8 bit
    uint8_t can_high = (motor.GetCanId() >> 8) & 0xff; //id high 8 bit

    can_frame frame{};
    frame.can_id = 0x7FF;
    frame.can_dlc = 4;
    frame.data[0] = can_low;
    frame.data[1] = can_high;
    frame.data[2] = 0xCC;
    frame.data[3] = 0x00;
  
    ::write(socketcan_fd_, &frame, sizeof(frame));
}

void Motor_Control::control_cmd(uint16_t id , uint8_t cmd)
{
    can_frame frame{};
    frame.can_id = id;
    frame.can_dlc = 8;

    frame.data[0] = 0xff;
    frame.data[1]=  0xff;
    frame.data[2] = 0xff;
    frame.data[3] = 0xff;
    frame.data[4] = 0xff;
    frame.data[5]=  0xff;
    frame.data[6] = 0xff;
    frame.data[7] = cmd;          //2025年12月12日: data[7]为0xFC为使能，0xFD为失能。
    ::write(socketcan_fd_, &frame, sizeof(frame));
}

void Motor_Control::write_motor_param(Motor &DM_Motor,uint8_t RID,const uint8_t data[4])
{   
    read_write_save=true;//发送写参数命令，返回的数据和常规返回的不一样，需要单独处理

    uint16_t id = DM_Motor.GetCanId();
    uint8_t can_low = id & 0xff;
    uint8_t can_high = (id >> 8) & 0xff;

    can_frame frame{};
    frame.can_id = 0x7FF;
    frame.can_dlc = 8;

    frame.data[0] = can_low;
    frame.data[1]=  can_high;
    frame.data[2] = 0x55;
    frame.data[3] = RID;
    frame.data[4] = data[0];
    frame.data[5]=  data[1];
    frame.data[6] = data[2];
    frame.data[7] = data[3];
    ::write(socketcan_fd_, &frame, sizeof(frame));
}

void Motor_Control::set_zero_position(Motor &DM_Motor)
{
    control_cmd(DM_Motor.GetCanId()+DM_Motor.GetMotorMode(), 0xFE);
}

/**
 * 2025年12月12日：此接口对应手册《DM-J4310-2EC V1.1减速电机说明书V1.0.pdf》第7页中的"MIT模式下控制帧"
 * @control_mit - MIT模式下控制电机
 * @DM_Motor: 控制的电机对象
 * @kp: 位置比例系数
 * @kd: 位置微分系数
 * @q: 给定位置
 * @dq: 给定速度
 * @tau: 转矩
 * */
void Motor_Control::control_mit(Motor &DM_Motor, float kp, float kd, float q, float dq, float tau)
{
    // 位置、速度和扭矩采用线性映射的关系将浮点型数据转换成有符号的定点数据
    static auto float_to_uint = [](float x, float xmin, float xmax, uint8_t bits) -> uint16_t {
        float span = xmax - xmin;
        float data_norm = (x - xmin) / span;
        uint16_t data_uint = data_norm * ((1 << bits) - 1);
        return data_uint;
    };
    uint16_t id = DM_Motor.GetCanId();
    if(motors.find(id) == motors.end())
    {
        std::cerr << "[Error] In control_mit,no motor with id " << DM_Motor.GetCanId() << " is registered." << std::endl;
        std::exit(-1);  // 终止程序，返回非 0 表示错误
    }
    auto& m = motors[id];

    // 2025年12月14日：kp和kd都占12位,Kp 的范围为[0,500]，Kd 的范围为[0,5]
    uint16_t kp_uint = float_to_uint(kp, 0, 500, 12);
    uint16_t kd_uint = float_to_uint(kd, 0, 5, 12);

    Limit_param limit_param_cmd = m->get_limit_param();
    
    // 位置占16位，最大12.5
    uint16_t q_uint = float_to_uint(q, -limit_param_cmd.Q_MAX, limit_param_cmd.Q_MAX, 16);
    
    // 速度占12位，最大50
    uint16_t dq_uint = float_to_uint(dq, -limit_param_cmd.DQ_MAX,limit_param_cmd.DQ_MAX, 12);
    
    // 转矩占12位，最大10
    uint16_t tau_uint = float_to_uint(tau, -limit_param_cmd.TAU_MAX, limit_param_cmd.TAU_MAX, 12);

    can_frame frame{};
    frame.can_id = id+MIT_MODE;  //id + 0;
    frame.can_dlc = 8;
    
    //data[0]和data[1]为位置给定
    frame.data[0] = (q_uint >> 8) & 0xff; 
    frame.data[1] = q_uint & 0xff;

    //data[2]和data[3]的低四位为速度给定; data[3]的高四位和data[4]为kp
    frame.data[2] = dq_uint >> 4;
    frame.data[3] = ((dq_uint & 0xf) << 4) | ((kp_uint >> 8) & 0xf);
    frame.data[4] = kp_uint & 0xff;

    //data[5]和data[6]的低四位为kd；//data[6]的高四位和data[7]为tau
    frame.data[5]= kd_uint >> 4;
    frame.data[6] = ((kd_uint & 0xf) << 4) | ((tau_uint >> 8) & 0xf);
    frame.data[7] = tau_uint & 0xff;
    
    ::write(socketcan_fd_, &frame, sizeof(frame));
}

/*2025年12月12日：此接口对应手册《DM-J4310-2EC V1.1减速电机说明书V1.0.pdf》第7页中的"位置速度模式下控制帧"*/
void Motor_Control::control_pos_vel(Motor &DM_Motor,float pos,float vel)
{
    uint16_t id = DM_Motor.GetCanId();
    if(motors.find(id) == motors.end())
    {
        std::cerr << "[Error] In control_pos_vel,no motor with id " << DM_Motor.GetCanId() << " is registered." << std::endl;
        std::exit(-1);  // 终止程序，返回非 0 表示错误
    }
    can_frame frame{};
    frame.can_id = id+POS_VEL_MODE;      //id + 0x100
    frame.can_dlc = 8;
    uint8_t *pbuf,*vbuf;
    pbuf=(uint8_t*)&pos;
    vbuf=(uint8_t*)&vel;

    frame.data[0] = *pbuf;
    frame.data[1] = *(pbuf+1);
    frame.data[2] = *(pbuf+2);
    frame.data[3] = *(pbuf+3);
    frame.data[4] = *vbuf;
    frame.data[5]=  *(vbuf+1);
    frame.data[6] = *(vbuf+2);
    frame.data[7] = *(vbuf+3);
    
    ::write(socketcan_fd_, &frame, sizeof(frame));
}

/*2025年12月12日：此接口对应手册《DM-J4310-2EC V1.1减速电机说明书V1.0.pdf》第8页的 ”速度模式下控制帧“*/
void Motor_Control::control_vel(Motor &DM_Motor,float vel)
{
    uint16_t id =DM_Motor.GetCanId();
    if(motors.find(id) == motors.end())
    {
        std::cerr << "[Error] In control_vel,no motor with id " << DM_Motor.GetCanId() << " is registered." << std::endl;
        std::exit(-1);  // 终止程序，返回非 0 表示错误
    }
    can_frame frame{};
    frame.can_id = id+VEL_MODE; //id + 0x200
    frame.can_dlc = 4;
    uint8_t *vbuf;
    vbuf=(uint8_t*)&vel;

    frame.data[0] = *vbuf;
    frame.data[1]=  *(vbuf+1);
    frame.data[2] = *(vbuf+2);
    frame.data[3] = *(vbuf+3);
    
    ::write(socketcan_fd_, &frame, sizeof(frame));
}
   

void Motor_Control::receive_param(uint8_t* data)
{
    uint16_t canID = (uint16_t(data[1]) << 8) | data[0];
    uint8_t RID = data[3];
    if (motors.find(canID) == motors.end())
    {
        std::cerr << "[Error] In receive_param,no motor with id " << canID << " is registered." << std::endl;
        std::exit(-1);  // 终止程序，返回非 0 表示错误
    }
    if(is_in_ranges(RID))
    {
        uint32_t data_uint32 = (uint32_t(data[7]) << 24) | (uint32_t(data[6]) << 16) | (uint32_t(data[5]) << 8) | data[4];
        motors[canID]->set_param(RID, data_uint32);
        if(RID==10)
        {   
            if(data_uint32==1)
            {
                motors[canID]->set_mode(MIT_MODE);
            }
            else if(data_uint32==2)
            {   
                motors[canID]->set_mode(POS_VEL_MODE);
            }
            else if(data_uint32==3)
            { 
                motors[canID]->set_mode(VEL_MODE);
            }
            else if(data_uint32==4)
            {
                motors[canID]->set_mode(POS_FORCE_MODE);
            }
        }
    }
    else
    {
        float data_float = uint8_to_float(data + 4);
        motors[canID]->set_param(RID, data_float);
    }   
}


/*
* @description: switch control mode 切换电机控制模式
* @param DM_Motor: motor object 电机对象
* @param mode: control mode 控制模式 like:damiao::MIT_MODE, damiao::POS_VEL_MODE, damiao::VEL_MODE, damiao::POS_FORCE_MODE
*/
bool Motor_Control::switchControlMode(Motor &DM_Motor, Control_Mode_Code mode)
{
    uint8_t write_data[4]={(uint8_t)mode, 0x00, 0x00, 0x00};
    uint8_t RID = 10;
    write_motor_param(DM_Motor,RID,write_data);
    if (motors.find(DM_Motor.GetCanId()) == motors.end())
    {
        std::cerr << "[Error] In switchControlMode,no motor with id " << DM_Motor.GetCanId() << " is registered." << std::endl;
        std::exit(-1);  // 终止程序
        return false;
    }
    
    return true;
}

/*
    * @description: change motor param 修改电机内部寄存器参数 具体寄存器列表请参考达妙手册
    * @param DM_Motor: motor object 电机对象
    * @param RID: register id 寄存器ID
    * @param data: param data 参数数据,大部分数据是float类型，其中如果是uint32类型的数据也可以直接输入整型的就行，函数内部有处理
    * @return: bool true or false  是否修改成功
    */
bool Motor_Control::change_motor_param(Motor &DM_Motor,uint8_t RID,float data)
{
    if(is_in_ranges(RID)) {
        //居然传进来的是整型的范围 救一下
        uint32_t data_uint32 = float_to_uint32(data);
        uint8_t *data_uint8;
        data_uint8=(uint8_t*)&data_uint32;
        write_motor_param(DM_Motor,RID,data_uint8);
    }
    else
    {
        //is float
        uint8_t *data_uint8;
        data_uint8=(uint8_t*)&data;
        write_motor_param(DM_Motor,RID,data_uint8);
    }
    if (motors.find(DM_Motor.GetCanId()) == motors.end())
    {   
        std::cerr << "[Error] In change_motor_param,no motor with id " << DM_Motor.GetCanId() << " is registered." << std::endl;
        std::exit(-1);  // 终止程序，返回非 0 表示错误
        return false;
    }
    return true;
}

/*
    * @description: change motor limit param 修改电机限制参数，这个修改的不是电机内部的寄存器参数，而是电机的限制参数
    * @param DM_Motor: motor object 电机对象
    * @param P_MAX: position max 位置最大值
    * @param Q_MAX: velocity max 速度最大值
    * @param T_MAX: torque max 扭矩最大值
    */
void Motor_Control::changeMotorLimit(Motor &DM_Motor,float P_MAX,float Q_MAX,float T_MAX)
{
    limit_param[DM_Motor.GetMotorType()]={P_MAX,Q_MAX,T_MAX};
}

// void Motor_Control::write()
// {   //static int64_t time=0;
//     for(const auto& m : *data_ptr_)
//     {//遍历该can接口下的所有电机
//         int motor_id = m.first;//这里指的是can_id
//         if(motors.find(motor_id) == motors.end())
//         {
//             std::cerr << "[Error] In write,no motor with id " << motor_id << " is registered." << std::endl;
//             std::exit(-1);  // 终止程序，返回非 0 表示错误
//         }
//         auto& it = motors[motor_id];

//         //2025年12月17日: 正弦波的值范围[-1, 1]，sin函数的参数传递的为当前时间距离1970年1月1日的总秒数。
//         float q = sin(std::chrono::system_clock::now().time_since_epoch().count() / 1e9);
        
//         //2025年12月17日：MIT模式控制命令，这里控制位置的变化，范围为[-8, 8]
//         control_mit(*it, 0, 0.3, 0,  q*8.0, 0);

//         //set_zero_position(*it);

//         //refresh_motor_status(*it);
//         //for(uint8_t i=0;i<82;i++)
//         //{
//             //read_motor_param(*it,i);
//        //  usleep(10000);
//        //}
//     }
// }

void Motor_Control::read()
{
    for(auto& m : *data_ptr_)
    {//遍历该can接口下的所有电机
        uint16_t motor_id = m.first;//这里指的是can_id
        if(motors.find(motor_id) == motors.end())
        {
            std::cerr << "[Error] In read,no motor with id " << motor_id<< " is registered." << std::endl;
            std::exit(-1);  // 终止程序，返回非 0 表示错误
        }
        auto& it = motors[motor_id];

        m.second.pos=  it->Get_Position();
        m.second.vel=  it->Get_Velocity();
        m.second.effort= it->Get_tau();
        float motor_temp = it->Get_Motor_Temp();
        float mos_temp = it->Get_Mos_Temp();
        int error_code= it->Get_Error_Code();
        
        std::cerr<<"MotorType: "<<it->GetMotorType()<<std::endl;
        std::cerr<<"pos: "<<m.second.pos<<" vel: "<<m.second.vel<<" effort: "<<m.second.effort<<std::endl;
        std::cerr<<"motor_temp: "<<motor_temp<<" mos_temp: "<<mos_temp<<" error_code: "<<error_code<<std::endl;
    }
}



bool Motor_Control::startReceiverThread(int thread_priority)
{
    // Frame reception is accomplished in a separate, event-driven thread.
    // See also: https://www.thegeekstuff.com/2012/04/create-threads-in-linux/
    // 标记为false，表示接收线程尚未被请求终止。  
    // 这个标志将在需要停止线程时被设置为true.
    terminate_receiver_thread_ = false;
    // 使用pthread_create函数创建一个新线程，该线程将执行socketcan_receiver_thread函数
    // receiver_thread_id_用于存储新创建的线程的标识符。
        // 第四个参数是传递给线程函数的参数，这里是当前SocketCAN类的实例指针（this）。  
    int rc = pthread_create(&receiver_thread_id_, nullptr, &Motor_Control::damiao_receiver_thread, this);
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
        std::cout << "[damiao] Failed to set real-time scheduling policy (SCHED_FIFO). " << std::endl;
        std::cout << "[damiao] This is normal when running without root privileges. " << std::endl;
        std::cout << "[damiao] Fallback to SCHED_OTHER (default scheduler)." << std::endl;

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


void* Motor_Control::damiao_receiver_thread(void* argv)
{
    /*
    * The first and only argument to this function
    * is the pointer to the object, which started the thread.
    */
    auto* this_ptr = (Motor_Control*)argv;
    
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
            // if(m.second->eha_is_enable())
            // {
            //     if(m.second->eha_get_mode() == EHA::EHA_MODE_POSITION)
            //     {
            //         m.second->eha_set_position();
            //     }
            //     else if (m.second->eha_get_mode() == EHA::EHA_MODE_TORQUE)
            //     {
            //         m.second->eha_set_pvt_cmd();
            //     }
            // }
            // 获取缓冲区所有的数据，直到为空
            while(1)
            {
                int len = ::read(this_ptr->socketcan_fd_, &rx_frame, CAN_MTU);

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

void Motor_Control::canframeCallback(const can_frame& frame)
{
    // 使用std::lock_guard自动管理mutex_的锁定和解锁，以确保线程安全  
    // 当guard对象被创建时，它会自动锁定mutex_；当guard对象被销毁（例如，离开作用域时），它会自动解锁mutex_
    std::lock_guard<std::mutex> guard(mutex_);
   // 注意：由于std::lock_guard的作用域是函数体内部，当frameCallback函数返回时，  
    // guard对象会被销毁，自动解锁mutex_，因此不需要手动解锁  
    static auto uint_to_float = [](uint16_t x, float xmin, float xmax, uint8_t bits) -> float {
        float span = xmax - xmin;
        float data_norm = float(x) / ((1 << bits) - 1);
        float data = data_norm * span + xmin;
        return data;
    };

    
    if(read_write_save)
    {   //这是发送保存参数或者写参数或者读参数返回的数据, 只有在read_write_save为true时才处理
        if(frame.data[2]==0x33 || frame.data[2]==0x55 || frame.data[2]==0xAA)  /* 分别是读参数，写参数，存储flash的反馈帧 */
        {//发的是读参数或写参数命令，返回对应寄存器参数
            if(frame.data[2]==0x33 || frame.data[2]==0x55)
            {
                receive_param(const_cast<uint8_t*>(&frame.data[0]));
            }
            read_write_save = false;
        }
        else
        {
            return;
        }
    }
    else  // 正常返回数据的canid就是帧id
    {   //这是正常返回的位置速度力矩数据
        uint16_t canID = (frame.data[0])&0x0F;
        uint16_t q_uint = (uint16_t(frame.data[1]) << 8) | frame.data[2];
        uint16_t dq_uint = (uint16_t(frame.data[3]) << 4) | (frame.data[4] >> 4);
        uint16_t tau_uint = (uint16_t(frame.data[4] & 0xf) << 8) | frame.data[5];

        uint16_t error_uint = (frame.data[0] >> 4)&0xf;
        uint16_t motor_temp_uint = uint16_t(frame.data[7]);
        uint16_t mos_temp_uint = uint16_t(frame.data[6]);
        if(motors.find(canID) == motors.end())
        {
            return;
        }
        auto m = motors[canID];
        Limit_param limit_param_receive = m->get_limit_param();
        float receive_q = uint_to_float(q_uint, -limit_param_receive.Q_MAX, limit_param_receive.Q_MAX, 16);
        float receive_dq = uint_to_float(dq_uint, -limit_param_receive.DQ_MAX, limit_param_receive.DQ_MAX, 12);
        float receive_tau = uint_to_float(tau_uint, -limit_param_receive.TAU_MAX, limit_param_receive.TAU_MAX, 12);
        float motor_temp = (float)motor_temp_uint;
        float mos_temp = (float)mos_temp_uint;
        
        m->receive_data(receive_q, receive_dq, receive_tau, motor_temp, mos_temp);  
        m->receive_error_code(error_uint);

               
    }
}


}
        
       

