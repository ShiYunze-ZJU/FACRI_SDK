#include "SEMotor/SEMotor.h"
#include "socketCAN/socketcanunblk.hpp"
#include <iostream>

int main()
{
    int fd = -1;
    std::cout << "enter can device name : such as can0" << std::endl;
    std::string can_dev_name;
    // std::cin >> can_dev_name;
    can_dev_name = "can0";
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
    semotor::SEMotor_Control SEM_ctl(fd);
    SEM_ctl.add_motor(11);
    SEM_ctl.get_motor(11)->semotor_enable_motor();
    SEM_ctl.get_motor(11)->semotor_set_control_mode(semotor::MODE_MIT);
    SEM_ctl.get_motor(11)->semotor_set_pvt_cmd(0.0, 0.0, 0.0, 0, 0);
    std::cout << "position: " << SEM_ctl.get_motor(11)->semotor_get_position() << std::endl;

    SEM_ctl.get_motor(11)->semotor_set_pvt_cmd(-2.0, 0.0, 0.0, 20, 1);
    getchar();
    std::cout << "position: " << SEM_ctl.get_motor(11)->semotor_get_position() << std::endl;

    std::cout << "set motor zero" << std::endl;

    std::cout << "position: " << SEM_ctl.get_motor(11)->semotor_get_position() << std::endl;

    SEM_ctl.get_motor(11)->semotor_disable_motor();

    getchar();

    return 0;
}