#include "SEENPIN/SEENPIN_protocol.hpp"
#include "socketCAN/socketcanunblk.hpp"
#include <iostream>

int main()
{
    int fd = -1;
    // std::cout << "enter can device name : such as can0" << std::endl;
    std::string can_dev_name;
    // std::cin >> can_dev_name;
    can_dev_name = "can0";
    int ret = can_init_for_canfd_socketcan(&fd, can_dev_name.c_str(), 1000000);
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

    seenpin::SEENPIN_Control seenpin_ctl(fd);
    int can_id = 0x01;
    int new_id = 0x02;
    seenpin_ctl.add_motor(can_id);

    seenpin_ctl.get_motor(can_id)->seenpin_enable_motor();
    seenpin_ctl.get_motor(can_id)->seenpin_set_heartbeat(0);
    seenpin_ctl.get_motor(can_id)->seenpin_set_reporting(0.0);

    std::cout << "if enabled " << seenpin_ctl.get_motor(can_id)->seenpin_is_enable();
    std::cout << "press enter to confirm !!!" << std::endl;

    getchar();
    // getchar();

    // bool result = seenpin_ctl.get_motor(can_id)->seenpin_reset_id(new_id);
    // std::cout << "修改id成功or失败: " << result << std::endl; 
    
    return 0;
}