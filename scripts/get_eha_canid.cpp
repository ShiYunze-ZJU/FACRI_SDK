#include "EHA/EHA_protocol.hpp"
#include "socketCAN/socketcanunblk.hpp"
#include <iostream>


int main(void)
{
    int fd = -1;
    std::cout << "enter can device name : such as can0" << std::endl;
    std::string can_dev_name;
    std::cin >> can_dev_name;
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

    EHA::EHA_Control eha_ctl(fd);
    std::vector<int> ids = eha_ctl.query_id();
    for(int id : ids)
    {
        std::cout << "EHA ID: " << id << std::endl;
    }
    return 0;
}
