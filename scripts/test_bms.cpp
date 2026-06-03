#include "socketCAN/socketcanunblk.hpp"
#include "BMS/BMS_protocol.hpp"
#include <iostream>
#include <string>
#include <csignal>
#include <unistd.h>
#include <atomic>


std::atomic<bool> running(true);
static void signal_handler(int sig)
{
	(void)sig;
	running = false;
}

int main(int argc, char *argv[])
{
    int sock;
	struct bms_info_phy info_phy;
	int ret;
    std::string can_name = "can0";

	printf("BMS CAN 通信测试\n");
	printf("使用接口: %s\n", can_name.c_str());

	/* 注册信号处理，以便优雅退出 */
	signal(SIGINT, signal_handler);
	signal(SIGTERM, signal_handler);

	/* 打开 CAN 套接字 */
	//sock = bms_can_open(ifname);
	ret = can_init_for_unblk_socketcan(&sock, can_name.c_str(), 1000000);
	if (ret != 0) {
		fprintf(stderr, "打开 CAN 接口 '%s' 失败\n", can_name.c_str());
		return -1;
	}

	printf("成功打开 CAN 套接字，按 Ctrl+C 停止。\n");

	/* 主循环：每 2 秒请求一次 BMS 信息 */
	while (running) 
    {
		ret = bms_request_info(sock, &info_phy, 1000);  /* 每帧超时 1 秒 */
		if (ret == 0) 
        {
			bms_print_info(&info_phy);
		} else 
        {
			fprintf(stderr, "获取 BMS 信息失败\n");
		}
		sleep(2);
	}

	::close(sock);
	printf("\n测试结束。\n");
}