#include "TAIHU/TAIHU_control.hpp"

namespace th
{
MotorControl::MotorControl(int socket_fd)
{
    
    nmt = std::make_shared<NMT>(socket_fd);
    sync = std::make_shared<SYNC>(socket_fd);
    sdo = std::make_shared<SDO>(socket_fd);
    pdo = std::make_shared<PDO>(sdo, socket_fd);
    nmt->get_joint_online_check();  // 检查所有电机是否在线

    startReceiverThread(thread_priority_);
    socket_fd_ = socket_fd;
    _mode_select = MODE_CYCLIC_SYNC_POSITION; // 默认循环同步位置模式
    
    
}


MotorControl::~MotorControl()
{
    stop_receiver_thread();
    pthread_join(receiver_thread_id_, nullptr);
    if (socket_fd_ >= 0) 
    {  // 只有有效才关闭
        close(socket_fd_);
        socket_fd_ = -1;    // 关闭后立刻置为 -1，防止重复关闭
    }
}
int MotorControl::add_motor(uint8_t node_id, float gear_reduction_ratio)
{
    if(motors.find(node_id) != motors.end())
    {
        std::cout << "node_id " << node_id << " already added" << std::endl;
        return -1;
    }
    else
    {
        motors[node_id] = std::make_shared<Motor>(node_id, gear_reduction_ratio);

        // pdo_remapp_for_nodeid(node_id);  // 只调用一次，不需要重复调用

        usleep(100000);
        pdo->start_RPDO1(node_id);  // 临时注释：需要TPDO1反馈状态字确认使能
        usleep(100000);
        pdo->start_TPDO2(node_id);
        usleep(100000);
        pdo->close_TPDO3(node_id);
        usleep(100000);

        pdo->start_RPDO1(node_id);
        usleep(100000);
        pdo->start_RPDO2(node_id);
        usleep(100000);
        // pdo->close_TPDO3(node_id);

        /* 2.设置加/减速度, 设定值为 0x1388, 0xFF */
        profile_velocity_set(node_id, 0x1388);
        usleep(100000);
        velocity_add(node_id, 0xFF);
        usleep(100000);
        velocity_diff(node_id, 0xFF);

        /* 4. 设置操作模式为轮廓位置模式,设定值为 1, SDO通信 */
        set_control_mode(node_id, _mode_select);   //MODE_CYCLIC_SYNC_POSITION   MODE_PROFILE_POSITION
        usleep(100000);
        
        /* 3. send NMT SWITCH_ON_NOT_ENABLE */
        nmt->send_NMT(SWITCH_ON_NOT_ENABLE, node_id);
        usleep(100000);

        return 0;
    }
}


std::vector<int> MotorControl::query_joint_ids()
{
    return nmt->get_joint_online_check();
}
// 2025年12月3日,控制模式设置
void MotorControl::set_control_mode(uint8_t node_id, uint8_t mode_select)
{
    // fprintf(stderr, "In %s at %d line, set control mode: %u\n", __FUNCTION__, __LINE__, mode_select);

    if (current_state != CONTROL && current_state != STOP)
    {
        _mode_select = mode_select;
        sdo->WriteSDO(node_id, 0x6060, 0x00, mode_select, 1);
        sync->send_SYNC();
        usleep(100000);
    }
    else
    {
        printf("current_state = CONTROL/STOP");
    }
    return;
}

// 2025年12月3日,设置加速度：0.01 转每秒/每毫秒
void MotorControl::velocity_add(uint8_t node_id, uint32_t data)
{
    // fprintf(stderr, "In %s at %d line, set add velocity: %u\n", __FUNCTION__, __LINE__, data);

    if (current_state != CONTROL && current_state != STOP)
    {
        sdo->WriteSDO(node_id, 0x6083, 0x00, data, 4);
    }
    else
    {
        printf("current_state = CONTROL/STOP");
    }
    return;
}

// 2025年12月3日,轮廓速度或最大轮廓速度设置
void MotorControl::profile_velocity(uint8_t node_id, uint32_t data)
{
    // fprintf(stderr, "In %s at %d line, set profile velocity: %u\n", __FUNCTION__, __LINE__, data);

    if (current_state != CONTROL && current_state != STOP)
    {
        sdo->WriteSDO(node_id, 0x6081, 0x00, data, 4);
    }
    else
    {
        printf("current_state = CONTROL/STOP");
    }
    return;
}

// 2025年12月3日, 轮廓减速度设置
void MotorControl::velocity_diff(uint8_t node_id, uint32_t data)
{
    // fprintf(stderr, "In %s at %d line, set diff velocity: %u\n", __FUNCTION__, __LINE__, data);

    if (current_state != CONTROL && current_state != STOP)
    {
        sdo->WriteSDO(node_id, 0x6084, 0x00, data, 4);
    }
    else
    {
        printf("current_state = CONTROL/STOP");
    }
    return;
}

// 2025年12月3日,轮廓速度设置
void MotorControl::profile_velocity_set(uint8_t node_id, uint32_t data)
{
    // fprintf(stderr, "In %s at %d line, set profile velocity: %u\n", __FUNCTION__, __LINE__, data);

    if (current_state != CONTROL && current_state != STOP)
    {
        sdo->WriteSDO(node_id, 0x6081, 0x00, data, 4);
    }
    else
    {
        printf("current_state = CONTROL/STOP");
    }
    return;
}

/**
 * @brief 重置故障
 * 
 * @return int 0: 失败, 1: 成功
 * @param node_id 电机节点ID
 */
int MotorControl::reset_fault(uint8_t node_id)
{
    int reset_success = 0;
    pdo->send_RPDO1(node_id, 0x80, 0x00);
    usleep(100000);

    if(get_motor(node_id)->is_fault())
    {
        reset_success = 0;
    }
    else
    {
        reset_success = 1;
    }
    return reset_success;
}

/**
 * @brief 使能控制字
 * 
 * @return int 0: 失败, 1: 成功
 * @param node_id 电机节点ID
 */
int MotorControl::Enable_controlword(uint8_t node_id)
{
    // fprintf(stderr, "In %s at %d line ...\n", __FUNCTION__, __LINE__);

    /* 检查故障 ， 有故障则重置故障， 无故障则使能控制字 */                                             
    if (get_motor(node_id)->is_fault()) 
    {  // Bit 3 = Fault                                                              
        pdo->send_RPDO1(node_id, 0x80, 0x00);                                                                    
        usleep(100000);                                                                                          
    }   
    // pdo->send_RPDO1(node_id, 0x80, 0x00);
    // usleep(100000);
    pdo->send_RPDO1(node_id, 0x06, 0x00);
    usleep(100000);
    pdo->send_RPDO1(node_id, 0x07, 0x00);
    usleep(100000);
    pdo->send_RPDO1(node_id, 0x0F, 0x00);
    usleep(200000);  
    
    sync->send_SYNC();
    current_state = JOINT_ENABLE;                                                                                
    return 1;                                                          
}
int MotorControl::Stop_controlword(uint8_t node_id)
{
    pdo->send_RPDO1(node_id, 0x70, 0x00);   // disable operation
    usleep(100000);
    pdo->send_RPDO1(node_id, 0x06, 0x00);   // switch on shutdown
    usleep(100000);
    pdo->send_RPDO1(node_id, 0x00, 0x00);  // disable voltage 关闭供电，关闭磁激励
    usleep(100000);
    // current_state = SWITCH_ON_NOT_ENABLE;
    current_state = STOP;
    return 0;
}

// 周期速度模式的速度设置
void MotorControl::velocity_set(uint8_t node_id, uint32_t velocity)
{
    // fprintf(stderr, "In %s at %d line, set velocity: %u\n", __FUNCTION__, __LINE__, velocity);

    if ((current_state == JOINT_ENABLE || current_state == CONTROL) && _mode_select == 0x09)
    {
        pdo->send_RPDO1(node_id, 0x0F, velocity);
    }
    else
    {
        printf("JOINT NOT ENABLE or no mode_select\n");
    }
    return;
}
void MotorControl::zero_position_set(uint8_t node_id)
{
    if ((current_state == JOINT_ENABLE || current_state == CONTROL) &&  (_mode_select == MODE_PROFILE_POSITION))
    {
        pdo->send_RPDO1(node_id, 0x3F, 0x00);
    }
    else if ((current_state == JOINT_ENABLE || current_state == CONTROL) && (_mode_select == MODE_CYCLIC_SYNC_POSITION) )
    {
        pdo->send_RPDO1(node_id, 0x0F, 0x00);
    }
    else
    {
        printf("JOINT NOT ENABLE or no mode_select");
    }
    return;
}
// 周期速度模式，速度设置为0
void MotorControl::zero_velocity_set(uint8_t node_id)
{
    // fprintf(stderr, "In %s at %d line, set velocity: %u\n", __FUNCTION__, __LINE__, 0);

    if ((current_state == JOINT_ENABLE || current_state == CONTROL) && _mode_select == 0x09)
    {
        pdo->send_RPDO1(node_id, 0x0F, 0x00);
    }
    else
    {
        printf("JOINT NOT ENABLE or no mode_select");
    }
    return;
}

/**
 * @brief 目标位置控制设置，无论轮廓位置还是周期位置模式都需要设置目标位置
 * 
 * @param node_id 电机节点ID
 * @param radians 目标位置弧度，can帧控制需要发送脉冲的cnt，所以弧度需转换为脉冲个数
 */
void MotorControl::position_set(uint8_t node_id, float radians)
{
    if ((current_state == JOINT_ENABLE || current_state == CONTROL) && ((_mode_select == MODE_CYCLIC_SYNC_POSITION) || (_mode_select == MODE_PROFILE_POSITION)))
    {

        // controlword = 0x3F,
        pdo->send_RPDO2(node_id, 0x0F, radiansToPulses(radians, get_motor(node_id)->get_reduction_ration()));
       
    }
    else
    {
        printf("JOINT NOT ENABLE ! or no mode_select");
    }
    return;
}

/**
 * @brief 目标相对位置控制设置，无论轮廓位置还是周期位置模式都需要设置目标位置
 * 
 * @param node_id 电机节点ID
 * @param radians 目标相对位置弧度，can帧控制需要发送脉冲的cnt，所以弧度需转换为脉冲个数
 */
void MotorControl::position_set_relative(uint8_t node_id, float radians)
{
    if ((current_state == JOINT_ENABLE || current_state == CONTROL) && ((_mode_select == MODE_CYCLIC_SYNC_POSITION) || (_mode_select == MODE_PROFILE_POSITION)))
    {

        // controlword = 0x7F, [4]:new_set_point, [5]:change_set_immediately, [6]:Abs/rel
        pdo->send_RPDO2(node_id, 0x7F, radiansToPulses(radians, get_motor(node_id)->get_reduction_ration()));
       
    }
    else
    {
        printf("JOINT NOT ENABLE ! or no mode_select");
    }
    return;
}

/**
 * position_set_radians-目标位置控制设置，无论轮廓位置还是周期位置模式都需要设置目标位置
 * @node_id: 关节电机的ID
 * @radians: 想要控制的位置弧度，can帧控制需要发送脉冲的cnt，所以弧度需转换为脉冲个数
 * @mechanical_ratio: 减速比，电机的种类不同，减速比不一样，分81(小电机)和101(大电机)
 */
void MotorControl::position_set_radians(uint8_t node_id, float radians, float mechanical_ratio)
{
    if ((current_state == JOINT_ENABLE || current_state == CONTROL) && ((_mode_select == MODE_CYCLIC_SYNC_POSITION) || (_mode_select == MODE_PROFILE_POSITION)))
    {
        pdo->send_RPDO2(node_id, 0x3F, radiansToPulses(radians, mechanical_ratio));
        // uint16_t ctrlword = (_mode_select == MODE_CYCLIC_SYNC_POSITION) ? 0x0F : 0x1F;
        // pdo->send_RPDO2(node_id, ctrlword, radiansToPulses(radians, mechanical_ratio));
        // pdo->send_RPDO2(node_id, 0x1F, radiansToPulses(radians, mechanical_ratio));
    }
    else
    {
        printf("JOINT NOT ENABLE ! or no mode_select");
    }
    return;
}


/**
 * position_set_radians_immediately-目标相对位置或绝对位置立即控制设置，无论轮廓位置还是周期位置模式都需要设置目标位置
 * @node_id: 关节电机的ID
 * @radians: 想要控制的位置弧度，can帧控制需要发送脉冲的cnt，所以弧度需转换为脉冲个数
 * @is_relative: 非零是相对位置设置，否则为绝对位置设置
 * @mechanical_ratio: 减速比，电机的种类不同，减速比不一样，分81(小电机)和101(大电机)
 */
void MotorControl::position_set_radians_immediately(uint8_t node_id, double radians, bool is_relative, float mechanical_ratio)
{
    if ((current_state == JOINT_ENABLE || current_state == CONTROL) && ((_mode_select == MODE_CYCLIC_SYNC_POSITION) || (_mode_select == MODE_PROFILE_POSITION)))
    {
        if (is_relative)
        {
            // controlword = 0x7F, [4]:new_set_point, [5]:change_set_immediately, [6]:Abs/rel
            pdo->send_RPDO2(node_id, 0x7F, radiansToPulses(radians, mechanical_ratio));
        }
        else
        {
            // controlword = 0x3F,
            pdo->send_RPDO2(node_id, 0x3F, radiansToPulses(radians, mechanical_ratio));
        }
    }
    else
    {
        printf("JOINT NOT ENABLE ! or no mode_select");
    }
    return;
}

/**
 * @brief 把当前位置设置为0，无论轮廓位置还是周期位置模式都需要设置目标位置
 * 
 * @param node_id 电机节点ID
 */
void MotorControl::set_zero_point(uint8_t node_id)
{
    if (current_state == STOP)
    {                                                                                                   
        printf("current_state = STOP!");                                                              
        return;                                                                                      
    }                                                                                                   
                                                                                                        
    int ret;                                                                                            
                                                                                                    
    // 1. 读取当前位置 0x6064                                                                           
    ret = sdo->ReadCommandSDO(node_id, 0x6064);                                                       
    if (ret <= 0)                                                                                       
    {                                                                                                   
        printf("ReadCommandSDO 0x6064 failed\n");                                                       
        return;                                                                                      
    }                                                                                                   
                                                                                                        
    uint32_t pos_u32;                                                                                   
    ret = sdo->ReadDataSDO(node_id, 0x6064, 4, &pos_u32);                                             
    if (ret != 0)                                                                                       
    {                                                                                                   
        printf("ReadDataSDO 0x6064 failed, ret=%d\n", ret);                                             
        return;                                                                                      
    }                                                                                                 
    int32_t current_pos = (int32_t)pos_u32;                                                             
                                                                                                        
    // 2. 读取当前偏移量 0x2008                                                                         
    ret = sdo->ReadCommandSDO(node_id, 0x2008);                                                         
    if (ret <= 0)                                                                                       
    {                                                                                                   
        printf("ReadCommandSDO 0x2008 failed\n");                                                       
        return;                                                                                      
    }                                                                                                 
                                                                                                        
    uint32_t offset_u32;                                                                                
    ret = sdo->ReadDataSDO(node_id, 0x2008, 4, &offset_u32);                                          
    if (ret != 0)                                                                                       
    {                                                                                                   
        printf("ReadDataSDO 0x2008 failed, ret=%d\n", ret);                                             
        return;                                                                                      
    }                                                                                                 
    int32_t current_offset = (int32_t)offset_u32;                                                       
                                                                                                        
    // 3. 计算新偏移量                                                                                  
    int32_t new_offset = current_pos + current_offset;                                                                                                 
                                                                                                        
    // 4. 写入 0x2008                                                                                   
    sdo->WriteSDO(node_id, 0x2008, 0x00, new_offset, 4);                                                
    usleep(100000);                                                                                     
                                                                                                        
    // 5. 保存参数                                                                                      
    sdo->WriteSDO(node_id, 0x2000, 0x00, 0x01, 0x01);
    usleep(100000);                                                   
    printf("Set zero: current_pos=%d, current_offset=%d, new_offset=%d\n",
            current_pos, current_offset, new_offset);

    // 4. 写入 0x2008
    sdo->WriteSDO(node_id, 0x2008, 0x00, new_offset, 4);
    usleep(100000);

    // 5. 保存参数
    sdo->WriteSDO(node_id, 0x2000, 0x00, 0x01, 0x01);
    usleep(100000);

    printf("Zero point saved successfully\n");
    return;
}

/**
 * get_statusword_sdo-获取电机的状态字，通过对16位的解析可知电机的状态
 * @node_id: 关节电机ID
 * @data: 通过指针返回2个字节的状态
*/
int MotorControl::get_statusword_sdo(uint8_t node_id, uint32_t *data)
{
    int ret = -1;

    if (current_state != STOP)
    {
        // 发送读对应索引的数据请求命令，具体读什么请查看index,sub_index
        ret = sdo->ReadCommandSDO(node_id, INDEX_STATUSWORD);
        if (ret <= 0)
        {
            return -55;
        }

        return sdo->ReadDataSDO(node_id, INDEX_STATUSWORD, 2, data);
    }
    else
    {
        printf("current_state = STOP!");
        return -66;
    }
}

/**
 * get_velocity_sdo - 通过SDO通信方式获取指定ID的关节电机的当前速度并将读取的以0.01转/s的单位速度转换为弧度/s返回
 * 
 * @node_id: 关节电机ID
 * @velocity_radians: 获取的电机速度并转换0.01转/s的单位为弧度/s,通过指针返回
 * @mechanical_ratio: 减速比，大关节电机为101,小的为81，将0.01转/s的单位转换为弧度/s时需要用到
*/
int MotorControl::get_velocity_sdo(uint8_t node_id, double *velocity_radians, double mechanical_ratio)
{
    int ret = -1;

    if (current_state != STOP)
    {
        // 发送读对应索引的数据请求命令，具体读什么请查看index,sub_index
        ret = sdo->ReadCommandSDO(node_id, INDEX_ACTUAL_VELOCITY);
        if (ret <= 0)
        {
            return -55;
        }

        uint32_t velocity_100rps;
        sdo->ReadDataSDO(node_id, INDEX_ACTUAL_VELOCITY, 4, &velocity_100rps);

        printf("sudu sdo = %d\n", velocity_100rps);
        
        *velocity_radians = RpsToRadians(velocity_100rps, mechanical_ratio);

        return 0;
        
    }
    else
    {
        printf("current_state = STOP!");
        return -66;
    }
}



/**
 * get_velocity_pdo - 通过PDO的通信方式获取指定ID的关节电机的当前速度并将速度单位0.01转/s转换为弧度/s，同时获得状态字
 * 
 * @node_id: 关节电机ID
 * @sync: SYNC类型的引用，用来发送同步信号请求PDO反馈帧
 * @velocity_radians: 获取的电机位置脉冲数并转换为弧度,通过指针返回
 * @statusword: 获得的状态字通过指针返回
 * @mechanical_ratio: 减速比，大关节电机为101,小的为81，将脉冲转换为弧度时需要用到
 * 
 * 成功返回0,失败返回错误负值。
*/
int MotorControl::get_velocity_pdo(uint8_t node_id, SYNC &sync, double *velocity_radians, uint16_t *statusword, double mechanical_ratio)
{
    int read_count = 0;

    if (current_state != STOP)
    {
        // 发送一个周期的sync信号，请求所有映射的TPDO帧, 触发TPDO的反馈帧
        sync.send_SYNC();

        struct can_frame msg;
        while (read_count < 63)
        {
            // 从套接字读取 CAN 帧
            int ret = sdo->can_receive_frame(&msg, 10);
            if (ret != 1)
            {
                    // 在非阻塞模式下，当前没有数据可读，这是正常的情况，继续尝试
                    usleep(1000);
                    read_count++;
                    continue;
            }

            // TPDO
            if ((msg.can_id > 0x180) && (msg.can_id <= 0x18E))
            {
                uint8_t index = msg.can_id - 0x180; // 从1开始
                if (index != node_id) {
                    read_count++;
                    continue;
                }

                int32_t velocity_rps100 = (msg.data[5] << 24) | (msg.data[4] << 16) | (msg.data[3] << 8) | (msg.data[2]);
                
                // 0.01转/s 转换为 弧度/s
                *velocity_radians = RpsToRadians(velocity_rps100, mechanical_ratio);

                // 状态字
                *statusword = (msg.data[1] << 8) | (msg.data[0]);

                return 0;
            } else {
                read_count++;
            }
        }

        return -77;
    }
    else
    {
        printf("current_state = STOP!");
        return -88;
    }
}


/**
 * get_position_sdo - 通过SDO通信方式获取指定ID的关节电机的当前位置并将脉冲数转换为弧度
 * 
 * @node_id: 关节电机ID
 * @position_radians: 获取的电机位置脉冲数并转换为弧度,通过指针返回
 * @mechanical_ratio: 减速比，大关节电机为101,小的为81，将脉冲转换为弧度时需要用到
*/
int MotorControl::get_position_sdo(uint8_t node_id, double *position_radians, double mechanical_ratio)
{
    int ret = -1;

    if (current_state != STOP)
    {
        // 发送读对应索引的数据请求命令，具体读什么请查看index,sub_index
        ret = sdo->ReadCommandSDO(node_id, INDEX_ACTUAL_POSITION);
        if (ret <= 0)
        {
            return -55;
        }

        uint32_t position_pulses;
        ret = sdo->ReadDataSDO(node_id, INDEX_ACTUAL_POSITION, 4, &position_pulses);
        if (ret != 0) {
            return ret;
        }

        *position_radians = PulsesToradians(position_pulses, mechanical_ratio);
        
        return 0;
    }
    else
    {
        printf("current_state = STOP!");
        return -66;
    }
}


/**
 * get_position_pdo - 通过PDO的通信方式获取指定ID的关节电机的当前位置并将脉冲数转换为弧度，同时获得温度
 * 
 * @node_id: 关节电机ID
 * @sync: SYNC类型的引用，用来发送同步信号请求PDO反馈帧
 * @position_radians: 获取的电机位置脉冲数并转换为弧度,通过指针返回
 * @temp: 获得的温度通过temp指针返回
 * @mechanical_ratio: 减速比，大关节电机为101,小的为81，将脉冲转换为弧度时需要用到
 * 
 * 成功返回0,失败返回错误负值。
*/
int MotorControl::get_position_pdo(uint8_t node_id, double *position_radians, uint16_t *temp, double mechanical_ratio)
{
    int read_count = 0;

    if (current_state != STOP)
    {
        // 发送一个周期的sync信号，请求所有映射的TPDO帧, 出发TPDO的反馈帧
        sync->send_SYNC();

        struct can_frame msg;
        while (read_count < 63)
        {
            // 从套接字读取 CAN 帧
            int ret = sdo->can_receive_frame(&msg, 10);
            if (ret != 1)
            {
                    // 在非阻塞模式下，当前没有数据可读，这是正常的情况，继续尝试
                    usleep(1000);
                    read_count++;
                    continue;
            }

            // TPDO
            if ((msg.can_id > 0x280) && (msg.can_id <= 0x28E))
            {
                uint8_t motor_id = msg.can_id - 0x280; // 从0开始
                if (motor_id != node_id) {
                    read_count++;
                    continue;
                }

                int32_t position_pulses = (msg.data[3] << 24) | (msg.data[2] << 16) | (msg.data[1] << 8) | (msg.data[0]);
                
                // 脉冲转弧度
                *position_radians = PulsesToradians(position_pulses, mechanical_ratio);

                // 温度
                *temp = (msg.data[7] << 24) | (msg.data[6] << 16) | (msg.data[5] << 8) | (msg.data[4]);

                return 0;
            } else {
                read_count++;
            }
        }

        return -77;
    }
    else
    {
        printf("current_state = STOP!");
        return -88;
    }
}


/**
 * requestAllDataPDO - 通过PDO的方式获取准备所有电机的状态字、当前速度、当前位置、当前电流、当前电压，调用完毕后可调用getTPDOData接口获取
 *                     指定ID电机的解析后的状态数据
 * 
 * @sync: SYNC类型的引用，用来发送PDO反馈的请求数据
 * 
 * 请求完毕后会用来获取制定ID电机解析数据的接口如下，见PDO类中的定义
 * // 获取解析后的 TPDO 数据
 * const TPDOData &getTPDOData(uint8_t index) const
 * {
 *	  return tpdo_data[index];
    * }
    * 
    */

void MotorControl::requestAllDataPDO(SYNC &sync) 
{
    int read_count = 0;

    // 发送一个周期的sync信号，请求所有映射的TPDO帧, 出发TPDO的反馈帧
    sync.send_SYNC();

    struct can_frame msg;
    
    while (read_count < 63)
    {
        // 从套接字读取 CAN 帧
        int ret = sdo->can_receive_frame(&msg, 10);
        if (ret != 1)
        {
            // 在非阻塞模式下，当前没有数据可读，这是正常的情况，继续尝试
            usleep(1000);
            read_count++;
            continue;
        }

        // TPDO
        if((msg.can_id > 0x180 && msg.can_id <= 0x18E) || (msg.can_id > 0x280 && msg.can_id <= 0x28E) || (msg.can_id > 0x380 && msg.can_id <= 0x38E))
        {
            pdo->read_TPDO(msg);

        } 
        read_count++;
    }
}



// node_id设备PDO通道映射，映射canID、数据大小及功能对应的主索引及主索引值及长度。(总位数)
/**
 * @brief pdo_remapp_for_nodeid - 为指定ID的电机映射PDO通道
 * 该功能在首次使用电机、修改PDO映射、驱动器恢复出厂设置后调用，电机重启、重联不需要，因为该功能会把pdo映射写入电机的NVM里，长期存储
 * @param node_id: 电机节点ID
 */
void MotorControl::pdo_remapp_for_nodeid(uint8_t node_id)
{
    // 配置 TPDO1 通信参数, cob_id = 0x180, transmission_type = 0x01
    pdo->communication_TPDO1(node_id, 0x01);

    // 配置 TPDO1 映射参数
    uint32_t object1 = 0x60410010; // 对象 1, 6041h,表示状态字, 0010表示数据是16位
    uint32_t object2 = 0x606C0020; // 对象 2, 606Ch,表示当前速度，0020表示数据是32位
    pdo->mapping_TPDO1(node_id, 0x01, object1);
    pdo->mapping_TPDO1(node_id, 0x02, object2);

    // 配置 RPDO1 通信参数, cob_id = 0x202, transmission_type = 0x01
    pdo->communication_RPDO1(node_id, 0x01);

    // 配置 RPDO1 映射参数
    uint32_t object3 = 0x60400010; // 对象 1, 6040h,表示控制字
    uint32_t object4 = 0x60FF0020; // 对象 2, 60FFh,表示目标速度
    pdo->mapping_RPDO1(node_id, 0x01, object3);
    pdo->mapping_RPDO1(node_id, 0x02, object4);

    // 配置 TPDO2 通信参数, cob_id = 0x280, transmission_type = 0x01
    pdo->communication_TPDO2(node_id, 0x01);

    // 配置 TPDO2 映射参数
    uint32_t object5 = 0x60640020; // 对象 1, 6064h,表示当前位置
    uint32_t object6 = 0x200C0020; // 对象 2, 200Ch,表示当前温度
    pdo->mapping_TPDO2(node_id, 0x01, object5);
    pdo->mapping_TPDO2(node_id, 0x02, object6);

    // 配置 RPDO2 通信参数, cob_id = 0x202, transmission_type = 0x01
    pdo->communication_RPDO2(node_id, 0x01);

    // 配置 RPDO2 映射参数
    uint32_t object7 = 0x60400010; // 对象 1, 6040h,表示控制字
    uint32_t object8 = 0x607A0020; // 对象 2, 607Ah,表示目标位置
    pdo->mapping_RPDO2(node_id, 0x01, object7);
    pdo->mapping_RPDO2(node_id, 0x02, object8);

    // 配置 TPDO3 通信参数, cob_id = 0x380, transmission_type = 0x01
    pdo->communication_TPDO3(node_id, 0x01);

    // 配置 TPDO3 映射参数
    uint32_t object9 = 0x200E0020;	// 对象 1, 200Eh,表示当前总线电压
    uint32_t object10 = 0x60780020; // 对象 2, 6078h,表示当前电流
    pdo->mapping_TPDO3(node_id, 0x01, object9);
    pdo->mapping_TPDO3(node_id, 0x02, object10);

    // 根据手册第17页可知，保存参数为：索引 0x2000, 发1保存
    sdo->WriteSDO(node_id, 0x2000, 0x00, 0x01, 0x01);
}

int32_t MotorControl::radiansToPulses(double radians, double mechanical_ratio)
{
    double pulses = radians * (PULSES_PER_REVOLUTION / (2.0 * M_PI)) * mechanical_ratio;
    return static_cast<int32_t>(pulses);
}

// 将脉冲数转换为弧度, 大电机的减速比为101,小电机的减速比为81
double MotorControl::PulsesToradians(int32_t pulses, double mechanical_ratio)
{
    /* 转换为弧度 圈数越多数值越大 */
    double radians = (pulses / (PULSES_PER_REVOLUTION / (2.0 * M_PI))) / mechanical_ratio;
    /* to -pi ~ pi */
    radians = fmod(radians, 2.0 * M_PI);
    if (radians > M_PI) 
    {
        radians -= 2.0 * M_PI;
    } else if (radians < -M_PI) 
    {
        radians += 2.0 * M_PI;
    }
    else
    {
        /* do nothing */
    }
    return radians;
}

// 将rad/s转换为 rpm/s
/* radians 弧度数， mechanical_ratio  电机减速比 */
int32_t MotorControl::radiansToRps(double radians, float mechanical_ratio)
{
    double rps100 = (radians / (2.0 * M_PI)) * 100 * mechanical_ratio;
    return static_cast<int32_t>(rps100);
}

/* rps100 转*0.01/s, mechanical_ratio 电机减速比*/
double MotorControl::RpsToRadians(int32_t rps100, double mechanical_ratio)
{
    return ((rps100 * 2.0 * M_PI) / 100.0 / mechanical_ratio);
}



bool MotorControl::startReceiverThread(int thread_priority)
{
    // Frame reception is accomplished in a separate, event-driven thread.
    // See also: https://www.thegeekstuff.com/2012/04/create-threads-in-linux/
    // 标记为false，表示接收线程尚未被请求终止。  
    // 这个标志将在需要停止线程时被设置为true.
    terminate_receiver_thread_ = false;
    // 使用pthread_create函数创建一个新线程，该线程将执行socketcan_receiver_thread函数
    // receiver_thread_id_用于存储新创建的线程的标识符。
        // 第四个参数是传递给线程函数的参数，这里是当前MotorControl类的实例指针（this）。  
    int rc = pthread_create(&receiver_thread_id_, nullptr, &MotorControl::taihu_receiver_thread, this);
    if (rc != 0)
    {
        std::cout << "[TAIHU] Unable to start receiver thread" << std::endl;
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
        std::cout << "[TAIHU] Failed to set real-time scheduling policy (SCHED_FIFO). " << std::endl;
        std::cout << "[TAIHU] This is normal when running without root privileges. " << std::endl;
        std::cout << "[TAIHU] Fallback to SCHED_OTHER (default scheduler)." << std::endl;

        // 使用SCHED_OTHER策略（非实时调度），优先级参数会被忽略
        sched_param default_sched{ .sched_priority = 0 };
        pthread_setschedparam(receiver_thread_id_, SCHED_OTHER, &default_sched);
    }
    else
    {
        std::cout << "[TAIHU] Successfully set real-time scheduling policy (SCHED_FIFO)" << std::endl;
    }

    return true;
}

void* MotorControl::taihu_receiver_thread(void* argv)
{
     /*
    * The first and only argument to this function
    * is the pointer to the object, which started the thread.
    */
    // std::this_thread::sleep_for(std::chrono::milliseconds(10));
    auto* this_ptr = (MotorControl*)argv;

    can_frame rx_frame{};// 使用CAN帧结构体的默认构造函数进行初始化

    // Run until termination signal received
    this_ptr->receiver_thread_running_ = true;// 标记接收线程正在运行
    std::cout << "[INFO] Receiver thread started, sock_fd_: " << this_ptr->socket_fd_ << std::endl;

    // 循环运行，直到接收到终止信号
    while (!this_ptr->terminate_receiver_thread_ && this_ptr != nullptr)
    {
        if(!this_ptr->receiver_thread_running_ || this_ptr->get_current_state() == STOP)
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
        
        
        auto start_time = std::chrono::steady_clock::now();
        while(1)
        {
            int len = read(this_ptr->socket_fd_, &rx_frame, CAN_MTU);
            // std::cout << "[INFO] read len: " << len << std::endl;
            if (len != CAN_MTU)
            { 
                break; // 退出循环
            }
            else
            {
                // 成功读取数据，解析TPDO_DATA中的数据
                this_ptr->pdo->read_TPDO(rx_frame);
            }
        }
        /* 从TPDO_DATA中获取数据 */
        for(auto m : this_ptr->motors)
        {
            std::lock_guard<std::mutex> guard(this_ptr->mutex_);
            TPDOData l_tpd_data = this_ptr->pdo->getTPDOData(m.first);
            // 保存TPDO_DATA中数据
            m.second->save_callback_data( 
                PulsesToradians(l_tpd_data.current_position, m.second->get_reduction_ration()), 
                RpsToRadians(l_tpd_data.current_velocity, m.second->get_reduction_ration()), 
                l_tpd_data.current_electricity, l_tpd_data.status_word);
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
    // 标记接收线程已停止运行
    this_ptr->receiver_thread_running_ = false;
    // std::cout << "[INFO] Receiver thread stopped" << std::endl;
    return nullptr;
}

};
