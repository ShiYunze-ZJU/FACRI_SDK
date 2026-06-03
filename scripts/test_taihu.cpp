#include "TAIHU/TAIHU_control.hpp"
#include "socketCAN/socketcanunblk.hpp"
#include <sstream>
#include <iostream>
#include <cmath>
#include <chrono>
#include <thread>


int main() 
{
    std::string can_dev_name;
    std::cout << "input can device name: ";
    std::cin >> can_dev_name;
    int fd = 0;
    int can_id = 0x02;
    int ret = can_init_for_unblk_socketcan(&fd, can_dev_name.c_str(), 1000000);
    if(ret != 0)
    {
        std::cerr << "can init failed, ret: " << ret << std::endl;
        std::cerr << "can device name: " << can_dev_name << std::endl;
        std::cerr << "can fd: " << fd << std::endl;
        std::cerr << "please check if the device is up" << std::endl;
        return -1;
    }
    std::cout << "fd: " << fd << std::endl;
    std::cout << "ret: " << ret << std::endl;

    th::MotorControl motor_control(fd);
    // motor_control.stop_receiver_thread();

    // std::vector<int> motor_ids{8, 9, 10, 11, 12, 13, 14};
    // std::vector<double> ratios{101.0, 101.0, 101.0, 101.0, 101.0, 101.0, 81.0};

    // std::vector<int> motor_ids{8, 9, 10, 11, 12, 13, 14};
    // std::vector<double> ratios{101.0, 101.0, 101.0, 101.0, 101.0, 101.0, 81.0};

    std::vector<int> motor_ids{1, 2, 3, 4, 5, 6, 7};
    std::vector<double> ratios{101.0, 101.0, 101.0, 101.0, 101.0, 101.0, 81.0};

    for(int i = 0; i < motor_ids.size(); i++)
    {
        motor_control.add_motor(motor_ids[i], ratios[i]);
        motor_control.set_control_mode(motor_ids[i], th::MODE_CYCLIC_SYNC_POSITION);
    }
    motor_control.send_sync();
    for(int i = 0; i < motor_ids.size(); i++)
    {
        motor_control.Enable_controlword(motor_ids[i]);
    }
    motor_control.send_sync();
    for(int i = 0; i < motor_ids.size(); i++)
    {      
        motor_control.position_set(motor_ids[i], 0.0);
    }
    motor_control.send_sync();
    
    // 正弦轨迹参数
    const double amplitude = 0.2;        // 振幅：1.0 弧度（约57度）
    const double freq_hz = 1.0;          // 频率：0.5 Hz（周期2秒）
    const double sample_rate_hz = 200.0;  // 发送频率：50 Hz（PPM模式不需要太高）
    const auto period_ms = std::chrono::milliseconds(static_cast<int>(1000.0 / sample_rate_hz));

    double t = 0.0;
    const double dt = 1.0 / sample_rate_hz;

    std::cout << "Start sine motion, press Ctrl+C to stop..." << std::endl;

    
    while(true)
    {
        double pos = amplitude * std::sin(2.0 * M_PI * freq_hz * t);
        for(int i = 0; i < motor_ids.size(); i++)
        {
            // motor_control.position_set_radians_immediately(can_id, pos, false, 101.0);
            if(i == 1)
            {
                motor_control.position_set(motor_ids[i], pos);
                usleep(100);
            }
        }
        motor_control.send_sync();

        for(int i = 0; i < motor_ids.size(); i++)
        {
            if(i == 1)
            {
                double curr_pos = motor_control.get_motor(motor_ids[i])->get_current_pos();
                bool is_enabled = motor_control.get_motor(motor_ids[i])->is_enabled();
                bool is_fault = motor_control.get_motor(motor_ids[i])->is_fault();
                std::cout << "target: " << pos << "  curr_pos: " << curr_pos
                        << "  is_enabled: " << is_enabled << "  is_fault: " << is_fault << std::endl;
            }
            
        }

        std::this_thread::sleep_for(period_ms);
        t += dt;
    }
    motor_control.Stop_controlword(can_id);
    return 0;
}


