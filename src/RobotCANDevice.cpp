#include "RobotCANDevice.hpp"
#include <iostream>

/**
 * init_devices - 初始化所有CAN设备
 ***/
void RobotCANDevice::init_devices(void)
{
    std::cout << "==========================================" << std::endl;
    std::cout << "============= init process ===============" << std::endl;

    /* 获取所有的can device fd */
    for(std::string can_name: _dev_names)
    {
        _canname2canfd[can_name] = -1;  /* 初始化can fd为-1 */
        std::string can_type = _canname2cantype[can_name];
        if (can_type == "CANFD")
        {
            int ret = can_init_for_canfd_socketcan(&_canname2canfd[can_name], can_name.c_str(), _canname2bitrate[can_name]);
            if (ret != 0)
            {
                std::cout << can_name << " socket is create failed, ret = " << ret << std::endl;
                exit(1);
            }
        }
        else
        {
            int ret = can_init_for_unblk_socketcan(&_canname2canfd[can_name], can_name.c_str(), _canname2bitrate[can_name]);
            if (ret != 0)
            {
                std::cout << can_name << " socket is create failed, ret = " << ret << std::endl;
                exit(1);
            }
        }
        
        /* save fd -> devtype  and fd -> canids */
        if(_canname2canfd[can_name] >= 0)  /* 句柄大于等于0，说明初始化成功，否则初始化失败 */
        {
            _canfd2canids[_canname2canfd[can_name]] = _canname2canids[can_name];
            _canfd2candev_map_int[_canname2canfd[can_name]] = _candev_map_int[can_name];
        }
    }
    
    /* 初始化所有的can device */
    for(const auto& fd_item : _canfd2canids)
    {
        int socketcan_fd = fd_item.first;
        for(int can_id: _canfd2canids[socketcan_fd])
        {
            switch (_canfd2candev_map_int[socketcan_fd][can_id])    /* 根据can fd和can id获取devtype 不同的id对应不同的can设备对应不同的协议 */
            {
                case E_TAIHU_DEVICE:
                    if (_th_controls.find(socketcan_fd) == _th_controls.end())
                    {
                        _th_controls.insert({socketcan_fd, std::make_shared<th::MotorControl>(socketcan_fd)});
                    }
                    _th_controls[socketcan_fd]->add_motor(can_id, _taihu_id2ratio[can_id]);
                    break;
                case E_EHA_DEVICE:
                    if (_eha_controls.find(socketcan_fd) == _eha_controls.end())
                    {
                        _eha_controls.insert({socketcan_fd, std::make_shared<EHA::EHA_Control>(socketcan_fd)});
                    }
                    _eha_controls[socketcan_fd]->add_motor(can_id);
                    break;
                case E_EMA_DEVICE:
                    if(_ema_controls.find(socketcan_fd) == _ema_controls.end())
                    {
                        _ema_controls.insert({socketcan_fd, std::make_shared<EMA::EMA_Control>(socketcan_fd)});
                    }
                    _ema_controls[socketcan_fd]->add_motor(can_id);
                    break;
                case E_SEENPIN_DEVICE:
                    if (_seenpin_controls.find(socketcan_fd) == _seenpin_controls.end())
                    {
                        _seenpin_controls.insert({socketcan_fd, std::make_shared<seenpin::SEENPIN_Control>(socketcan_fd)});
                    }
                    _seenpin_controls[socketcan_fd]->add_motor(can_id);
                    break;
                case E_DAMIAO_DEVICE:
                    /* code */
                    if (_fd2damio_motors.find(socketcan_fd) == _fd2damio_motors.end())
                    {
                        _fd2damio_motors.insert({socketcan_fd, std::make_shared<damiao::Motor_Control>(socketcan_fd)});
                    }
                    _fd2damio_motors[socketcan_fd]->addMotor(std::make_shared<damiao::Motor>(_damiao_type, _damiao_mode, can_id, _damiao_mstid));
                    break;
                case E_SEMOTOR_DEVICE:
                    /* code */
                    if (_fd2semotor_motors.find(socketcan_fd) == _fd2semotor_motors.end())
                    {
                        _fd2semotor_motors.insert({socketcan_fd, std::make_shared<semotor::SEMotor_Control>(socketcan_fd)});
                    }
                    _fd2semotor_motors[socketcan_fd]->add_motor(can_id);
                    break;
                default:
                    break;
            }
        }
    }
    /* eha device 相关 */
    

    /* ema device 相关 */
    


    for(auto &kv: _canfd2canids)
    {
        std::cout << "[init] can fd: " << kv.first << " can ids: ";
        for(int can_id: kv.second)
        {
            std::cout << can_id << " ";
        }
        std::cout << std::endl;
    }
    /* 12个自由度状态信息 */
    _12dof_data = new motor_data_12dof();

    std::cout << "============ finish init process =========" << std::endl;
    std::cout << "==========================================" << std::endl << std::endl;
}


void RobotCANDevice::close_devices(void)
{
    for(auto& fd_item : _canfd2canids)
    {
        int socketcan_fd = fd_item.first;
        if(socketcan_fd != -1)
        {
            close(socketcan_fd);
        } 
    }
}

/**
 * loadRLConfig - 加载RL配置文件
 * @yamlConfigFilePath: 配置文件路径
 * @return: 是否成功加载配置文件
 ***/
bool RobotCANDevice::loadRLConfig(std::string &yamlConfigFilePath)
{
    // load config file
    YAML::Node config_params_loader = YAML::LoadFile(yamlConfigFilePath);
    YAML::Node config_ids_and_type = config_params_loader["CAN_devices_setting"]["ids_and_type"];

    /* get all can ids and type for each device */
    for (const auto &kv : config_ids_and_type)
    {
        /* 1. save dev_name */
        _dev_names.push_back(kv.first.as<std::string>());
        /* 2. save canname -> canid -> devtype(string) */
        _candev_map_str[kv.first.as<std::string>()] = kv.second.as<std::unordered_map<int, std::string>>();
        _canname2canids[kv.first.as<std::string>()] = std::vector<int>();
        /* 3. save canname -> canid */
        for (const auto &kv2 : _candev_map_str[kv.first.as<std::string>()])
        {
            _canname2canids[kv.first.as<std::string>()].push_back(kv2.first);
        }
        /* 4. save canname -> canid -> devtype(int) */
        _candev_map_int[kv.first.as<std::string>()] = std::unordered_map<int, int>();
        for(const auto &kv2 : _candev_map_str[kv.first.as<std::string>()])
        {
            if(kv2.second == "E_TAIHU_DEVICE")
            {
                _candev_map_int[kv.first.as<std::string>()][kv2.first] = E_TAIHU_DEVICE;
            }
            else if(kv2.second == "E_EHA_DEVICE")
            {
                _candev_map_int[kv.first.as<std::string>()][kv2.first] = E_EHA_DEVICE;
            }
            else if(kv2.second == "E_EMA_DEVICE")
            {
                _candev_map_int[kv.first.as<std::string>()][kv2.first] = E_EMA_DEVICE;
            }
            else if(kv2.second == "E_SEENPIN_DEVICE")
            {
                _candev_map_int[kv.first.as<std::string>()][kv2.first] = E_SEENPIN_DEVICE;
            }
            else if(kv2.second == "E_DAMIAO_DEVICE")
            {
                _candev_map_int[kv.first.as<std::string>()][kv2.first] = E_DAMIAO_DEVICE;
            }   
            else if(kv2.second == "E_SEMOTOR_DEVICE")
            {
                _candev_map_int[kv.first.as<std::string>()][kv2.first] = E_SEMOTOR_DEVICE;
            }
        }
    }

    YAML::Node config_can_devices_bitrate = config_params_loader["CAN_devices_setting"]["bitrate"];
    /* get all bitrate for each device */
    _canname2bitrate = config_can_devices_bitrate.as<std::unordered_map<std::string, int>>();

    YAML::Node config_devices_cantype = config_params_loader["CAN_devices_setting"]["cantype"];
    _canname2cantype = config_devices_cantype.as<std::unordered_map<std::string, std::string>>();
    // for (const auto &kv : config_can_devices_bitrate)
    // {
    //     _canname2bitrate[kv.first.as<std::string>()] = kv.second.as<int>();
    // }
    /* get all ratio for each taihu device */

    /* ###################################################################  */
    /* #######################  taihu_id2ratio config 可选 ##############################  */
    if(config_params_loader["CAN_devices_setting"]["taihu_id2ratio"])
    {
        _taihu_id2ratio = config_params_loader["CAN_devices_setting"]["taihu_id2ratio"].as<std::unordered_map<int, double>>();
    }    

    /* ###################################################################  */
    /* #######################  dof config 可选 ##############################  */
    if(config_params_loader["CAN_devices_setting"]["dof2dev_name"])
    {
        _dof2dev_name = config_params_loader["CAN_devices_setting"]["dof2dev_name"].as<std::unordered_map<int, std::string>>();
    }
    if(config_params_loader["CAN_devices_setting"]["dof2idx"])
    {
        _dof2idx = config_params_loader["CAN_devices_setting"]["dof2idx"].as<std::unordered_map<int, int>>();
    }
    if(config_params_loader["CAN_devices_setting"]["dof"])
    {
        _dof_num = config_params_loader["CAN_devices_setting"]["dof"].as<int>();
    }

    /* ###################################################################  */
    /* #######################  cout info ##############################  */
    std::cout << "==========================================" << std::endl;
    std::cout << "============ load yaml config ============" << std::endl;
    for (const auto &dev_name : _dev_names)
    {
        std::cout << dev_name << std::endl << "    bitrate: " << _canname2bitrate[dev_name] << std::endl;
        std::cout << "    can ids and type: ";
        for (const auto &can_id : _canname2canids[dev_name])
        {
            std::cout << "0x" << std::hex << can_id << std::dec << ": " << _candev_map_str[dev_name][can_id] << ", ";
        }
        std::cout << std::endl;
    }
    std::cout << "dof: " << _dof_num << std::endl;
    for (const auto &kv : _dof2dev_name)
    {
        std::cout << "    " << kv.first << " -> " << kv.second << std::endl;
    }
    std::cout << std::endl;
    for (const auto &kv : _dof2idx)
    {
        std::cout << "    " << kv.first << " -> " << kv.second << std::endl;
    }
    std::cout << std::endl;

    std::cout << "--- taihu_id2ratio: ";
    for (const auto &kv : _taihu_id2ratio)
    {
        std::cout << " 0x" << std::hex << kv.first << std::dec << ": " << kv.second << ", ";
    }
    std::cout << std::endl;
    std::cout << "============= finish load config =========" << std::endl;
    std::cout << "==========================================" << std::endl;
    
    return true;
}

/**
 * enable_device - 使能CAN设备
 * @socketcan_fd: socketCAN通信描述符
 * @can_id: 电机ID
 ***/
void RobotCANDevice::enable_device(int socketcan_fd, int can_id)
{
    int ret;
    switch (_canfd2candev_map_int[socketcan_fd][can_id])    /* 根据can fd和can id获取devtype 不同的id对应不同的can设备对应不同的协议 */
    {
        case E_TAIHU_DEVICE:
            // // 使能电机
            _th_controls[socketcan_fd]->set_control_mode(can_id, th::MODE_CYCLIC_SYNC_POSITION);
            _th_controls[socketcan_fd]->Enable_controlword(can_id);
            break;
        case E_EHA_DEVICE:
            ret = _eha_controls[socketcan_fd]->get_motor(can_id)->eha_set_enable();
            break;
        case E_EMA_DEVICE:
            /* EMA 不需要使能，上电就可以 */
            /* code */
            break;
        case E_SEENPIN_DEVICE:
            ret = _seenpin_controls[socketcan_fd]->get_motor(can_id)->seenpin_enable_motor();
            _seenpin_controls[socketcan_fd]->get_motor(can_id)->seenpin_set_heartbeat(0.0);
            _seenpin_controls[socketcan_fd]->get_motor(can_id)->seenpin_set_reporting(0.0);
            break;
        case E_DAMIAO_DEVICE:
            /* code */
            _fd2damio_motors[socketcan_fd]->enable_device(can_id);
            break;
        case E_SEMOTOR_DEVICE:
            /* code */
            _fd2semotor_motors[socketcan_fd]->get_motor(can_id)->semotor_enable_motor();
            break;
        default:
            break;
    }
    usleep(100000); /* 等待100ms 令设备完全使能 */
}
/**
 * disable_device - 失能CAN设备
 * @socketcan_fd: socketCAN通信描述符
 * @can_id: 电机ID
 ***/
void RobotCANDevice::disable_device(int socketcan_fd, int can_id)
{
    int ret;
    switch (_canfd2candev_map_int[socketcan_fd][can_id])    /* 根据can fd和can id获取devtype 不同的id对应不同的can设备对应不同的协议 */
    {
        case E_TAIHU_DEVICE:
            _th_controls[socketcan_fd]->Stop_controlword(can_id);
            break;
        case E_EHA_DEVICE:
            // _eha_controls[socketcan_fd]->motors[can_id]->eha_set_mode(EHA::EHA_MODE_STANDBY);
            ret = _eha_controls[socketcan_fd]->get_motor(can_id)->eha_set_disable();

            break;
        case E_EMA_DEVICE:
            /* code */
            break;
        case E_SEENPIN_DEVICE:
            ret = _seenpin_controls[socketcan_fd]->get_motor(can_id)->seenpin_disable_motor();
            break;
        case E_DAMIAO_DEVICE:
            _fd2damio_motors[socketcan_fd]->disable_device(can_id);
            break;
        case E_SEMOTOR_DEVICE:  
            /* code */
            _fd2semotor_motors[socketcan_fd]->get_motor(can_id)->semotor_disable_motor();
            break;
        default:
            break;
    }
    usleep(100000); /* 等待100ms 令设备完全失能 */
}

bool RobotCANDevice::is_motor_fault(int socketcan_fd, int can_id)   /* 判断电机是否故障 */
{
    bool is_fault = false;
    switch (_canfd2candev_map_int[socketcan_fd][can_id])    /* 根据can fd和can id获取devtype 不同的id对应不同的can设备对应不同的协议 */
    {
        case E_TAIHU_DEVICE:
            is_fault = _th_controls[socketcan_fd]->get_motor(can_id)->is_fault();
            break;
        case E_EHA_DEVICE:
            is_fault = _eha_controls[socketcan_fd]->get_motor(can_id)->eha_is_fault();
            break;
        case E_EMA_DEVICE:
            is_fault = _ema_controls[socketcan_fd]->get_motor(can_id)->ema_is_fault();
            break;
        case E_SEENPIN_DEVICE:
            is_fault = _seenpin_controls[socketcan_fd]->get_motor(can_id)->seenpin_is_fault();
            break;
        case E_DAMIAO_DEVICE:
            is_fault = _fd2damio_motors[socketcan_fd]->get_motor(can_id)->is_motor_fault();
            break;
        case E_SEMOTOR_DEVICE:  
            is_fault = _fd2semotor_motors[socketcan_fd]->get_motor(can_id)->semotor_is_fault();
            break;
        default:
            break;
    }
    return is_fault;
}

void RobotCANDevice::enable_device(std::string can_name, int can_id)   /* 使能can device */
{
    int socketcan_fd = _canname2canfd[can_name];
    enable_device(socketcan_fd, can_id);
}
void RobotCANDevice::disable_device(std::string can_name, int can_id)   /* 失能can device */
{
    int socketcan_fd = _canname2canfd[can_name];
    disable_device(socketcan_fd, can_id);
}

bool RobotCANDevice::is_motor_fault(std::string can_name, int can_id)   /* 判断电机是否故障 */
{
    int socketcan_fd = _canname2canfd[can_name];
    return is_motor_fault(socketcan_fd, can_id);
}
/**
 * get_motor_pvt - 获取电机PVT数据
 * @socketcan_fd: socketCAN通信描述符
 * @can_id: 电机ID
 * @data: 电机PVT数据结构体指针
 ***/
void RobotCANDevice::get_motor_pvt(int socketcan_fd, int can_id, st_motor_data *data)
{
    int ret;
    switch (_canfd2candev_map_int[socketcan_fd][can_id])    /* 根据can fd和can id获取devtype 不同的id对应不同的can设备对应不同的协议 */
    {
        case E_TAIHU_DEVICE:
            data->q = _th_controls[socketcan_fd]->get_motor(can_id)->get_current_pos();
            data->qd = _th_controls[socketcan_fd]->get_motor(can_id)->get_current_vel();
            data->tau = _th_controls[socketcan_fd]->get_motor(can_id)->get_current_torque();
            break;
        case E_EHA_DEVICE:
            data->q = _eha_controls[socketcan_fd]->get_motor(can_id)->eha_get_position() / 1000.0f;
            data->qd = _eha_controls[socketcan_fd]->get_motor(can_id)->eha_get_velocity() / 1000.0f;
            data->tau = _eha_controls[socketcan_fd]->get_motor(can_id)->eha_get_force();
            break;
        case E_EMA_DEVICE:
            data->q = _ema_controls[socketcan_fd]->get_motor(can_id)->ema_get_position();
            data->qd = _ema_controls[socketcan_fd]->get_motor(can_id)->ema_get_velocity();
            data->tau = _ema_controls[socketcan_fd]->get_motor(can_id)->ema_get_torque();
            break;
        case E_SEENPIN_DEVICE:
            data->q = _seenpin_controls[socketcan_fd]->get_motor(can_id)->seenpin_get_position() / 1000.0; /* mm to m */
            data->qd = _seenpin_controls[socketcan_fd]->get_motor(can_id)->seenpin_get_velocity() / 1000.0; /* mm/s to m/s */
            data->tau = _seenpin_controls[socketcan_fd]->get_motor(can_id)->seenpin_get_force();
            break;
        case E_DAMIAO_DEVICE:
            data->q = _fd2damio_motors[socketcan_fd]->get_motor(can_id)->Get_Position();
            data->qd = _fd2damio_motors[socketcan_fd]->get_motor(can_id)->Get_Velocity();
            data->tau = _fd2damio_motors[socketcan_fd]->get_motor(can_id)->Get_tau();
            break;
        case E_SEMOTOR_DEVICE:  
            /* code */
            data->q = _fd2semotor_motors[socketcan_fd]->get_motor(can_id)->semotor_get_position();
            data->qd = _fd2semotor_motors[socketcan_fd]->get_motor(can_id)->semotor_get_speed();
            data->tau = _fd2semotor_motors[socketcan_fd]->get_motor(can_id)->semotor_get_torque();
            break;
        default:
            break;
    }
}

/**
 * get_position - 获取电机位置
 * @socketcan_fd: socketCAN通信描述符
 * @can_id: 电机ID
 * @position: 电机位置 单位：弧度（旋转电机）或米（线性电机）
 ***/
float RobotCANDevice::get_position(int socketcan_fd, int can_id)
{
    int ret = 0;
    float pos = 0.0;
    switch (_canfd2candev_map_int[socketcan_fd][can_id])    /* 根据can fd和can id获取devtype 不同的id对应不同的can设备对应不同的协议 */
    {
        case E_TAIHU_DEVICE:
            pos = _th_controls[socketcan_fd]->get_motor(can_id)->get_current_pos();
            break;
        case E_EHA_DEVICE:
            pos = _eha_controls[socketcan_fd]->motors[can_id]->eha_get_position() / 1000.0f;
            break;
        case E_EMA_DEVICE:
            /* 获取位置 */
            pos = _ema_controls[socketcan_fd]->get_motor(can_id)->ema_get_position();
            break;
        case E_SEENPIN_DEVICE:
            pos = _seenpin_controls[socketcan_fd]->get_motor(can_id)->seenpin_get_position() / 1000.0; /* mm to m */
            break;
        case E_DAMIAO_DEVICE:
            pos = _fd2damio_motors[socketcan_fd]->get_motor(can_id)->Get_Position();
            break;
        case E_SEMOTOR_DEVICE:      
            pos = _fd2semotor_motors[socketcan_fd]->get_motor(can_id)->semotor_get_position();
            break;
        default:
            break;
    }
    return pos;
}
/**
 * get_velocity - 获取电机速度
 * @socketcan_fd: socketCAN通信描述符
 * @can_id: 电机ID
 * @velocity: 电机速度 单位：弧度/秒（旋转电机）或米/秒（线性电机）
 ***/
float RobotCANDevice::get_velocity(int socketcan_fd, int can_id)
{
    int ret;
    float velocity = 0.0;
    switch (_canfd2candev_map_int[socketcan_fd][can_id])    /* 根据can fd和can id获取devtype 不同的id对应不同的can设备对应不同的协议 */
    {
        case E_TAIHU_DEVICE:
            velocity = _th_controls[socketcan_fd]->get_motor(can_id)->get_current_vel();
            break;
        case E_EHA_DEVICE:
            velocity = _eha_controls[socketcan_fd]->motors[can_id]->eha_get_velocity() / 1000.0f;
            break;
        case E_EMA_DEVICE:
            velocity = _ema_controls[socketcan_fd]->get_motor(can_id)->ema_get_velocity();
            break;
        case E_SEENPIN_DEVICE:
            velocity = _seenpin_controls[socketcan_fd]->motors[can_id]->seenpin_get_velocity();
            break;
        case E_DAMIAO_DEVICE:
            velocity = _fd2damio_motors[socketcan_fd]->get_motor(can_id)->Get_Velocity();
            break;
        case E_SEMOTOR_DEVICE:  
            velocity = _fd2semotor_motors[socketcan_fd]->get_motor(can_id)->semotor_get_speed();
            break;
        default:
            break;
    }
    return velocity;
}
/**
 * get_torque - 获取电机扭矩
 * @socketcan_fd: socketCAN通信描述符
 * @can_id: 电机ID
 * @torque: 电机扭矩 单位：Nm（旋转电机）或N（线性电机）
 ***/
float RobotCANDevice::get_torque(int socketcan_fd, int can_id)    /* 获取扭矩 */
{
    float torque = 0.0;
    switch (_canfd2candev_map_int[socketcan_fd][can_id])    /* 根据can fd和can id获取devtype 不同的id对应不同的can设备对应不同的协议 */
    {
        case E_TAIHU_DEVICE:
            torque = _th_controls[socketcan_fd]->get_motor(can_id)->get_current_torque();
            break;
        case E_EHA_DEVICE:
            torque = _eha_controls[socketcan_fd]->motors[can_id]->eha_get_force();
            break;
        case E_EMA_DEVICE:
            torque = _ema_controls[socketcan_fd]->get_motor(can_id)->ema_get_torque();
            break;
        case E_SEENPIN_DEVICE:
            torque = _seenpin_controls[socketcan_fd]->motors[can_id]->seenpin_get_force();
            break;
        case E_DAMIAO_DEVICE:
            torque = _fd2damio_motors[socketcan_fd]->get_motor(can_id)->Get_tau();
            break;
        case E_SEMOTOR_DEVICE:  
            torque = _fd2semotor_motors[socketcan_fd]->get_motor(can_id)->semotor_get_torque();
            break;
        default:
            break;
    }
    return torque;
}
/**
 * get_motor_info - 获取电机信息
 * @socketcan_fd: socketCAN通信描述符
 * @can_id: 电机ID
 * @info: 电机信息结构体指针
 ***/
void RobotCANDevice::get_motor_info(int socketcan_fd, int can_id, st_motor_info *info)   /* 获取电机数据 temperature, voltage, current, power, drive_temp */
{
    switch (_canfd2candev_map_int[socketcan_fd][can_id])    /* 根据can fd和can id获取devtype 不同的id对应不同的can设备对应不同的协议 */
    {
        case E_TAIHU_DEVICE:
            break;
        case E_EHA_DEVICE:
            info->motor_temp = _eha_controls[socketcan_fd]->motors[can_id]->eha_get_motor_temp();
            info->drive_temp = _eha_controls[socketcan_fd]->motors[can_id]->eha_get_mos_temp();
            info->voltage = 0.0;
            info->current = 0.0;
            info->power = 0.0;
            break;
        case E_EMA_DEVICE:
            info->motor_temp = _ema_controls[socketcan_fd]->motors[can_id]->ema_get_motor_temp();
            info->drive_temp = _ema_controls[socketcan_fd]->motors[can_id]->ema_get_driver_temp();
            info->voltage = _ema_controls[socketcan_fd]->motors[can_id]->ema_get_voltage();
            info->current = _ema_controls[socketcan_fd]->motors[can_id]->ema_get_current();
            info->power = _ema_controls[socketcan_fd]->motors[can_id]->ema_get_power();
            break;
        case E_SEENPIN_DEVICE:
            /* code */
            break;
        case E_DAMIAO_DEVICE:
            info->motor_temp = _fd2damio_motors[socketcan_fd]->get_motor(can_id)->Get_Motor_Temp();
            info->drive_temp = _fd2damio_motors[socketcan_fd]->get_motor(can_id)->Get_Mos_Temp();
            /* 达妙的电压只有欠压和过压的标志，欠压低于20V，所以这里就设置成20v, 过压设置成50v， 其他设置成正常 */
            if(_fd2damio_motors[socketcan_fd]->get_motor(can_id)->Get_Error_Code() ==  damiao::ERROR_OVER_VOLTAGE)
            {
                info->voltage = 50.0;
            }
            else if (_fd2damio_motors[socketcan_fd]->get_motor(can_id)->Get_Error_Code() ==  damiao::ERROR_UNDER_VOLTAGE)
            {
                info->voltage = 20.0;
            }
            else
            {
                info->voltage = 48.0;
            }
            
            info->current = 0.0;
            info->power = 0.0;
            break;
        default:
            break;
    }
}

float RobotCANDevice::get_position(std::string can_name, int can_id)   /* 获取位置 */
{
    int can_fd = _canname2canfd[can_name];
    return get_position(can_fd, can_id);
}
float RobotCANDevice::get_velocity(std::string can_name, int can_id)   /* 获取速度 */
{
    int can_fd = _canname2canfd[can_name];
    return get_velocity(can_fd, can_id);
}
float RobotCANDevice::get_torque(std::string can_name, int can_id)   /* 获取扭矩 */
{
    int can_fd = _canname2canfd[can_name];
    return get_torque(can_fd, can_id);
}
void RobotCANDevice::get_motor_pvt(std::string can_name, int can_id, st_motor_data *data)    /* 获取电机数据 position, velocity, torque */
{
    int can_fd = _canname2canfd[can_name];
    get_motor_pvt(can_fd, can_id, data);
}
void RobotCANDevice::get_motor_info(std::string can_name, int can_id, st_motor_info *info)    /* 获取电机数据 temperature, voltage, current, power, drive_temp */
{
    int can_fd = _canname2canfd[can_name];
    get_motor_info(can_fd, can_id, info);
}


/**
 * get_position_all - 获取所有电机位置
 * @socketcan_fd: socketCAN通信描述符
 * @can_id: 电机ID
 * @position: 电机位置 单位：弧度（旋转电机）或米（线性电机）
 ***/
std::vector<float> RobotCANDevice::get_position_all()
{
    std::vector<float> positions;
    for (const auto &kv : _canfd2candev_map_int)
    {
        for (const auto &kv2 : kv.second)
        {
            positions.push_back(get_position(kv.first, kv2.first));
        }
    }
    return positions;
}
/**
 * get_motor_data_all - 获取所有电机数据
 * @socketcan_fd: socketCAN通信描述符
 * @can_id: 电机ID
 * @data: 电机数据结构体指针
 ***/
// std::unordered_map<int, std::unordered_map<int, st_motor_data*>>* RobotCANDevice::get_motor_data_all()
// {
//     st_motor_data* can_id_pvt = new st_motor_data();
//     std::unordered_map<int, st_motor_data*> can_motor_pvt;
//     for (const auto &kv : _canfd2candev_map_int)
//     {
//         for (const auto &kv2 : kv.second)
//         {
//             get_motor_pvt(kv.first, kv2.first, can_id_pvt);
//             can_motor_pvt[kv2.first] = can_id_pvt;
//         }
//         _motor_data_pvt[kv.first] = can_motor_pvt;
//     }
//     delete can_id_pvt;
//     return &_motor_data_pvt;
// }
/**
 * get_motor_info_all - 获取所有电机信息
 * @socketcan_fd: socketCAN通信描述符
 * @can_id: 电机ID
 * @info: 电机信息结构体指针
 ***/
// std::unordered_map<int, std::unordered_map<int, st_motor_info*>>* RobotCANDevice::get_motor_info_all()
// {
//     st_motor_info* can_id_info = new st_motor_info();
//     std::unordered_map<int, st_motor_info*> can_motor_info;
//     for (const auto &kv : _canfd2candev_map_int)
//     {
//         for (const auto &kv2 : kv.second)
//         {
//             get_motor_info(kv.first, kv2.first, can_id_info);
//             can_motor_info[kv2.first] = can_id_info;
//         }
//         _motor_info[kv.first] = can_motor_info;
//     }
//     delete can_id_info;
//     return &_motor_info;
// }

/**
 * set_motor_zeropoint - 设置电机零点
 * @socketcan_fd: socketCAN通信描述符
 * @device_id: 电机ID
 ***/
void RobotCANDevice::set_motor_zeropoint(int socketcan_fd, int can_id)
{
    switch (_canfd2candev_map_int[socketcan_fd][can_id])    /* 根据can fd和can id获取devtype 不同的id对应不同的can设备对应不同的协议 */
    {
        case E_TAIHU_DEVICE:
            /* 支持，TBD */
            break;
        case E_EHA_DEVICE:
            // ema_set_motor_zeropoint(socketcan_fd, can_id);
            break;
        case E_EMA_DEVICE:
            /* 不支持 */
            break;
        case E_SEENPIN_DEVICE:
            /* 支持，TBD */
            break;
        case E_DAMIAO_DEVICE:
             _fd2damio_motors[socketcan_fd]->set_zero_position(*(_fd2damio_motors[socketcan_fd]->get_motor(can_id)));
            break;
        default:
            break;
    }
}
/**
 * set_motor_pvt_command - 设置电机PVT指令
 * @socketcan_fd: socketCAN通信描述符
 * @device_id: 电机ID
 * @cmd: 电机PVT指令结构体指针
 ***/
void RobotCANDevice::set_motor_pvt_command(int socketcan_fd, int can_id, st_motor_cmd *cmd)
{
    int ret;
    EHA::EHA_JointControlCmd _eha_phy;
    EMA::EMA_ForcePositionHybridCmd _ema_pvt_phy;
    switch (_canfd2candev_map_int[socketcan_fd][can_id])    /* 根据can fd和can id获取devtype 不同的id对应不同的can设备对应不同的协议 */
    {
        case E_TAIHU_DEVICE:
            break;
        case E_EHA_DEVICE:
            if(_eha_controls[socketcan_fd]->motors[can_id]->eha_get_mode() != EHA::EHA_MODE_TORQUE)
            {
                _eha_controls[socketcan_fd]->motors[can_id]->eha_set_mode(EHA::EHA_MODE_TORQUE);
            }
            _eha_phy.motor_mode = EHA::EHA_MODE_TORQUE;   /* pvt混合控制模式 */
            _eha_phy.kp_phy = cmd->kp;
            _eha_phy.kd_phy = cmd->kd;
            _eha_phy.pos_phy_mm = cmd->q_des * 1000.0;
            _eha_phy.spd_phy_mms = cmd->qd_des * 1000.0;
            _eha_phy.feedforward_phy_N = cmd->tau_ff;
            ret = _eha_controls[socketcan_fd]->motors[can_id]->eha_set_pvt_cmd(&_eha_phy);
            break;
        case E_EMA_DEVICE:
            if(_ema_controls[socketcan_fd]->motors[can_id]->ema_get_mode() != EMA::EMA_MODE_PVT)
            {
                _ema_controls[socketcan_fd]->motors[can_id]->ema_set_mode(EMA::EMA_MODE_PVT);
            }
            _ema_pvt_phy.kp_phy = cmd->kp;
            _ema_pvt_phy.kd_phy = cmd->kd;
            _ema_pvt_phy.pos_phy_du = cmd->q_des;
            _ema_pvt_phy.spd_phy_rpm = cmd->qd_des;
            _ema_pvt_phy.torque_phy_nm = cmd->tau_ff;
            ret = _ema_controls[socketcan_fd]->motors[can_id]->ema_set_pvt(&_ema_pvt_phy);
            break;
        case E_SEENPIN_DEVICE:
            if(_seenpin_controls[socketcan_fd]->motors[can_id]->seenpin_get_mode() != seenpin::PVT_MODE)
            {
                _seenpin_controls[socketcan_fd]->motors[can_id]->seenpin_set_mode(seenpin::PVT_MODE);
            }
            _seenpin_controls[socketcan_fd]->motors[can_id]->seenpin_set_pvt(cmd->kp, cmd->kd, cmd->q_des * 1000.0, cmd->qd_des * 1000.0, cmd->tau_ff);
            break;
        case E_DAMIAO_DEVICE:
            if(_fd2damio_motors[socketcan_fd]->get_motor(can_id)->GetMotorMode() != damiao::MIT_MODE)
            {
                _fd2damio_motors[socketcan_fd]->switchControlMode(*_fd2damio_motors[socketcan_fd]->get_motor(can_id), damiao::MIT);
            }
            _fd2damio_motors[socketcan_fd]->control_mit(*_fd2damio_motors[socketcan_fd]->get_motor(can_id), cmd->kp, cmd->kd, cmd->q_des, cmd->qd_des, cmd->tau_ff);
            break;
        case E_SEMOTOR_DEVICE:
            if(_fd2semotor_motors[socketcan_fd]->get_motor(can_id)->semotor_get_control_mode() != semotor::MODE_MIT)
            {
                _fd2semotor_motors[socketcan_fd]->get_motor(can_id)->semotor_set_control_mode(semotor::MODE_MIT);
            }
            _fd2semotor_motors[socketcan_fd]->get_motor(can_id)->semotor_set_pvt_cmd(cmd->q_des, cmd->qd_des, cmd->tau_ff, cmd->kp, cmd->kd);
            break;
        default:
            break;
    }
}

/**
 * set_motor_position - 设置电机位置
 * @socketcan_fd: socketCAN通信描述符
 * @device_id: 电机ID
 * @position: 电机位置 单位：弧度（旋转电机）或米（线性电机）
 ***/
void RobotCANDevice::set_motor_position(int socketcan_fd, int can_id, float position)
{
    int ret;
    switch (_canfd2candev_map_int[socketcan_fd][can_id])    /* 根据can fd和can id获取devtype 不同的id对应不同的can设备对应不同的协议 */
    {
        case E_TAIHU_DEVICE:
            _th_controls[socketcan_fd]->position_set(can_id, position);
            break;
        case E_EHA_DEVICE:
            if(_eha_controls[socketcan_fd]->motors[can_id]->eha_get_mode() != EHA::EHA_MODE_POSITION)
            {
                _eha_controls[socketcan_fd]->motors[can_id]->eha_set_mode(EHA::EHA_MODE_POSITION);
            }
            ret = _eha_controls[socketcan_fd]->motors[can_id]->eha_set_position(position * 1000.0);
            break;
        case E_EMA_DEVICE:
            if(_ema_controls[socketcan_fd]->motors[can_id]->ema_get_mode() != EMA::EMA_MODE_POSITION)
            {
                _ema_controls[socketcan_fd]->motors[can_id]->ema_set_mode(EMA::EMA_MODE_POSITION);
            }
            ret = _ema_controls[socketcan_fd]->motors[can_id]->ema_set_position(position, 0.0);
            break;
        case E_SEENPIN_DEVICE:
            if(_seenpin_controls[socketcan_fd]->motors[can_id]->seenpin_get_mode() != seenpin::POSITION_MODE)
            {
                _seenpin_controls[socketcan_fd]->motors[can_id]->seenpin_set_mode(seenpin::POSITION_MODE);
            }
            _seenpin_controls[socketcan_fd]->motors[can_id]->seenpin_set_position(position * 1000.0, 0.0);
            break;
        case E_DAMIAO_DEVICE:
            if(_fd2damio_motors[socketcan_fd]->get_motor(can_id)->GetMotorMode() != damiao::POS_VEL_MODE)
            {
                _fd2damio_motors[socketcan_fd]->switchControlMode(*_fd2damio_motors[socketcan_fd]->get_motor(can_id), damiao::POS_VEL);
            }
            _fd2damio_motors[socketcan_fd]->control_pos_vel(*_fd2damio_motors[socketcan_fd]->get_motor(can_id), position, 0.5);
        default:
            break;
    }
}

/**
 * set_motor_velocity - 设置电机速度
 * @socketcan_fd: socketCAN通信描述符
 * @device_id: 电机ID
 * @velocity: 电机速度 单位：m/s 或 rad/s
 ***/
void RobotCANDevice::set_motor_velocity(int socketcan_fd, int can_id, float velocity)
{
    switch (_canfd2candev_map_int[socketcan_fd][can_id])    /* 根据can fd和can id获取devtype 不同的id对应不同的can设备对应不同的协议 */
    {
        case E_TAIHU_DEVICE:
            // _th_controls[socketcan_fd]->set_velocity(can_id, velocity);
            break;
        case E_EHA_DEVICE:
            /* code */
            break;
        case E_EMA_DEVICE:
            /* code */
            break;
        case E_SEENPIN_DEVICE:
            if(_seenpin_controls[socketcan_fd]->motors[can_id]->seenpin_get_mode() != seenpin::SPEED_MODE)
            {
                _seenpin_controls[socketcan_fd]->motors[can_id]->seenpin_set_mode(seenpin::SPEED_MODE);
            }
            _seenpin_controls[socketcan_fd]->motors[can_id]->seenpin_set_speed(velocity * 1000.0);  // 速度单位：mm/s
            break;
        case E_DAMIAO_DEVICE:
            if(_fd2damio_motors[socketcan_fd]->get_motor(can_id)->GetMotorMode() != damiao::VEL_MODE)
            {
                _fd2damio_motors[socketcan_fd]->switchControlMode(*_fd2damio_motors[socketcan_fd]->get_motor(can_id), damiao::VEL);
            }
            _fd2damio_motors[socketcan_fd]->control_vel(*_fd2damio_motors[socketcan_fd]->get_motor(can_id), velocity);
            break;
        default:
            break;
    }
}

void RobotCANDevice::set_motor_torque(int socketcan_fd, int can_id, float torque)
{
    switch (_canfd2candev_map_int[socketcan_fd][can_id])    /* 根据can fd和can id获取devtype 不同的id对应不同的can设备对应不同的协议 */
    {
        case E_TAIHU_DEVICE:
           
            break;
        case E_EHA_DEVICE:
            /* code */
            break;
        case E_EMA_DEVICE:
            /* code */
            break;
        case E_SEENPIN_DEVICE:
            if(_seenpin_controls[socketcan_fd]->motors[can_id]->seenpin_get_mode() != seenpin::FORCE_MODE)
            {
                _seenpin_controls[socketcan_fd]->motors[can_id]->seenpin_set_mode(seenpin::FORCE_MODE);
            }
            _seenpin_controls[socketcan_fd]->motors[can_id]->seenpin_set_force(torque);  // 力单位：N
            break;
        case E_DAMIAO_DEVICE:
            /* code */
            break;
        default:
            break;
    }
}


void RobotCANDevice::set_motor_pvt_command(std::string can_name, int can_id, st_motor_cmd *cmd)   /* 设置电机指令 */
{
    int socketcan_fd = _canname2canfd[can_name];
    set_motor_pvt_command(socketcan_fd, can_id, cmd);
}
void RobotCANDevice::set_motor_position(std::string can_name, int can_id, float position)  /* 设置电机位置 */
{
    int socketcan_fd = _canname2canfd[can_name];
    set_motor_position(socketcan_fd, can_id, position);
}
void RobotCANDevice::set_motor_velocity(std::string can_name, int can_id, float velocity)   /* 设置电机速度 */
{
    int socketcan_fd = _canname2canfd[can_name];
    set_motor_velocity(socketcan_fd, can_id, velocity);
}
void RobotCANDevice::set_motor_torque(std::string can_name, int can_id, float torque)   /* 设置电机扭矩 */
{
    int socketcan_fd = _canname2canfd[can_name];
    set_motor_torque(socketcan_fd, can_id, torque);
}
void RobotCANDevice::set_motor_zeropoint(std::string can_name, int can_id)   /* 设置电机零点 */
{
    int socketcan_fd = _canname2canfd[can_name];
    set_motor_zeropoint(socketcan_fd, can_id);
}


 /* 使能can devices */
void RobotCANDevice::enable_devices_all()
{
    for (const auto &kv : _canfd2candev_map_int)
    {
        for (const auto &kv2 : kv.second)
        {
            enable_device(kv.first, kv2.first);
        }
    }
}


// void RobotCANDevice::distroy_motor_data_all()
// {
//     for (const auto &kv : _motor_data_pvt)
//     {
//         for (const auto &kv2 : kv.second)
//         {
//             delete kv2.second;
//         }
//         _motor_data_pvt[kv.first].clear();
//     }
//     _motor_data_pvt.clear();

//     for (const auto &kv : _motor_info)
//     {
//         for (const auto &kv2 : kv.second)
//         {
//             delete kv2.second;
//         }
//         _motor_info[kv.first].clear();
//     }
//     _motor_info.clear();
// }


void RobotCANDevice::disable_devices_all()
{
    for (const auto &kv : _canfd2candev_map_int)
    {
        for (const auto &kv2 : kv.second)
        {
            disable_device(kv.first, kv2.first);
        }
    }
}

void RobotCANDevice::set_dof_pvt_command(int dof_id, st_motor_cmd *cmd)   /* 设置自由度指令 */
{
    int socketcan_fd = _canname2canfd[_dof2dev_name[dof_id]];
    int can_id = _dof2idx[dof_id];
    set_motor_pvt_command(socketcan_fd, can_id, cmd);
}

void RobotCANDevice::set_dof_position(int dof_id, float position)   /* 设置自由度位置 */
{
    int socketcan_fd = _canname2canfd[_dof2dev_name[dof_id]];
    int can_id = _dof2idx[dof_id];
    set_motor_position(socketcan_fd, can_id, position);
}

void RobotCANDevice::set_dof_velocity(int dof_id, float velocity)   /* 设置自由度速度 */
{
    int socketcan_fd = _canname2canfd[_dof2dev_name[dof_id]];
    int can_id = _dof2idx[dof_id];
    set_motor_velocity(socketcan_fd, can_id, velocity);
}

void RobotCANDevice::set_dof_torque(int dof_id, float torque)   /* 设置自由度扭矩 */
{
    int socketcan_fd = _canname2canfd[_dof2dev_name[dof_id]];
    int can_id = _dof2idx[dof_id];
    set_motor_torque(socketcan_fd, can_id, torque);
}

void RobotCANDevice::set_dof_zeropoint(int dof_id)            /* 设置自由度零点 */
{
    int socketcan_fd = _canname2canfd[_dof2dev_name[dof_id]];
    int can_id = _dof2idx[dof_id];
    set_motor_zeropoint(socketcan_fd, can_id);
}

        
void RobotCANDevice::get_dof_pvt(int dof_id, st_motor_data *data)    /* 获取自由度数据 position, velocity, torque */
{
    int socketcan_fd = _canname2canfd[_dof2dev_name[dof_id]];
    int can_id = _dof2idx[dof_id];
    get_motor_pvt(socketcan_fd, can_id, data);
}


void RobotCANDevice::set_pvt_command_12dof(motor_command_12dof *cmd)  /* 设置12个自由度 */
{
    st_motor_cmd motor_cmd;
    if(!is_12dof_enabled())
    {
        return;
    }
    for(int i = 0; i < 12; i++)
    {

        motor_cmd.q_des = cmd->q_des[i];
        motor_cmd.qd_des = cmd->qd_des[i];
        motor_cmd.tau_ff = cmd->tau_ff[i];
        motor_cmd.kp = cmd->kp[i];
        motor_cmd.kd = cmd->kd[i];

        int socketcan_fd = _canname2canfd[_dof2dev_name[i]];
        int can_id = _dof2idx[i];
        set_motor_pvt_command(socketcan_fd, can_id, &motor_cmd);
    }
}

motor_data_12dof* RobotCANDevice::get_pvt_data_12dof()  /* 获取12个自由度状态信息 */
{
    st_motor_data motor_data;
    
    for(int i = 0; i < 12; i++)
    {
        int socketcan_fd = _canname2canfd[_dof2dev_name[i]];
        int can_id = _dof2idx[i];
        get_motor_pvt(socketcan_fd, can_id, &motor_data);
        
        _12dof_data->q[i] = motor_data.q;
        _12dof_data->qd[i] = motor_data.qd;
        _12dof_data->tau[i] = motor_data.tau;
    }
    return _12dof_data;
}



bool RobotCANDevice::enable_devices_12dof()   /* 使能12个自由度 */
{
    _12dof_enabled = true;
    st_motor_cmd motor_cmd;
    motor_cmd.q_des = 0.0;
    motor_cmd.qd_des = 0.0;
    motor_cmd.tau_ff = 0.0;
    motor_cmd.kp = 0.0;
    motor_cmd.kd = 0.0;
    for(int i = 0; i < 12; i++)
    {
        int socketcan_fd = _canname2canfd[_dof2dev_name[i]];
        int can_id = _dof2idx[i];
        enable_device(socketcan_fd, can_id);
        set_motor_pvt_command(socketcan_fd, can_id, &motor_cmd);
    }

    /* enable head waist */
    enable_device("can0", 0x01);
    enable_device("can0", 0x02);
    enable_device("can0", 9);
    enable_device("can1", 14);
    enable_device("can1", 15);
    /* zero force */
    set_motor_pvt_command("can0", 0x01, &motor_cmd);
    set_motor_pvt_command("can0", 0x02, &motor_cmd);
    set_motor_pvt_command("can0", 9, &motor_cmd);
    set_motor_pvt_command("can1", 14, &motor_cmd);
    set_motor_pvt_command("can1", 15, &motor_cmd);



    /***设置逐步变指令 3s完成 */
    double during_time_ms = 3000.0; // 单位毫秒3s完成
    double waist_yaw_target = 0.0, waist_left_target = 0.0252, waist_right_target = 0.0252, head_pitch_target = 0.0, head_yaw_target = 0.15;
    st_motor_data motor_data_waist_yaw, motor_data_waist_left, motor_data_waist_right, motor_data_head_yaw, motor_data_head_pitch;

    usleep(20000); // 等待200ms,否则收不到数据,导致读到的数据为0

    get_motor_pvt("can0", 0x01, &motor_data_head_yaw);
    get_motor_pvt("can0", 0x02, &motor_data_head_pitch);
    get_motor_pvt("can0", 9, &motor_data_waist_yaw);
    get_motor_pvt("can1", 14, &motor_data_waist_left);
    get_motor_pvt("can1", 15, &motor_data_waist_right);

    std::cout << "当前位置" << motor_data_waist_left.q << std::endl;

    auto start_time = std::chrono::steady_clock::now();

    while(true)
    {
        auto current_time = std::chrono::steady_clock::now();
        
        double ratio = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - start_time).count() / during_time_ms;
        ratio = std::min(ratio, 1.0);

        /* head pitch and yaw */
        motor_cmd.kp = 40;
        motor_cmd.kd = 1;
        motor_cmd.q_des = head_yaw_target * ratio + (1.0 - ratio) * motor_data_head_yaw.q;
        motor_cmd.qd_des = 0.0;
        motor_cmd.tau_ff = 0.0;
        set_motor_pvt_command("can0", 0x1, &motor_cmd);    // head yaw

        motor_cmd.kp = 40;
        motor_cmd.kd = 1;
        motor_cmd.q_des = head_pitch_target * ratio + (1.0 - ratio) * motor_data_head_pitch.q;
        motor_cmd.qd_des = 0.0;
        motor_cmd.tau_ff = 0.0;
        set_motor_pvt_command("can0", 0x02, &motor_cmd);    // head pitch


        /* 小象的 waist yaw */
        motor_cmd.kp = 130;
        motor_cmd.kd = 1;
        motor_cmd.q_des = waist_yaw_target * ratio + (1.0 - ratio) * motor_data_waist_yaw.q;
        motor_cmd.qd_des = 0.0;
        motor_cmd.tau_ff = 0.0;
        set_motor_pvt_command("can0", 9, &motor_cmd);    // waist yaw

        /* 新剑传动的waist left right */
        motor_cmd.kp = 8;
        motor_cmd.kd = 0.05;
        motor_cmd.q_des = waist_left_target * ratio + (1.0 - ratio) * motor_data_waist_left.q;
        motor_cmd.qd_des = 0.0;
        motor_cmd.tau_ff = 0.0;
        set_motor_pvt_command("can1", 14, &motor_cmd);    // waist left
        motor_cmd.kp = 8;
        motor_cmd.kd = 0.05;
        motor_cmd.qd_des = 0.0;
        motor_cmd.tau_ff = 0.0;
        motor_cmd.q_des = waist_right_target * ratio + (1.0 - ratio) * motor_data_waist_right.q;
        set_motor_pvt_command("can1", 15, &motor_cmd);    // waist right

        std::this_thread::sleep_for(std::chrono::milliseconds(10)); /* 等待20ms */

        if(std::chrono::duration_cast<std::chrono::milliseconds>(current_time - start_time).count() >= during_time_ms)
        {
            break;
        }
    }    
    return true;
}

bool RobotCANDevice::disable_devices_12dof()   /* 失能12个自由度 */
{
    _12dof_enabled = false;
    for(int i = 0; i < 12; i++)
    {
        int socketcan_fd = _canname2canfd[_dof2dev_name[i]];
        int can_id = _dof2idx[i];
        disable_device(socketcan_fd, can_id);
    }

    /* enable head waist */    
    disable_device("can0", 0x01);
    disable_device("can0", 0x02);
    disable_device("can0", 9);
    disable_device("can1", 14);
    disable_device("can1", 15);

    return true;
}

std::vector<bool> RobotCANDevice::is_motor_fault_12dof()   /* 判断12个自由度是否故障 */
{
    std::vector<bool> is_fault(12, false);
    for(int i = 0; i < 12; i++)
    {
        int socketcan_fd = _canname2canfd[_dof2dev_name[i]];
        int can_id = _dof2idx[i];
        is_fault[i] = is_motor_fault(socketcan_fd, can_id);
    }
    return is_fault;
}
