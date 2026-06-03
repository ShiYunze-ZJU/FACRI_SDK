#include <stdio.h>
#include <stdlib.h>
#include <pthread.h>
#include <unistd.h>
#include <cstring>
#include <fcntl.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <linux/can.h>
#include <linux/if.h>
#include <linux/can/raw.h>

#include "socketCAN/socketcanblk.hpp"
#include "LOG/log.hpp"

/**
 * can_init_for_blk_socketcan - 创建阻塞型通讯的socketCAN套接字，套接字绑定到can网络标号，设置波特率。
 * @socketcan_fd: 输出参数，输出创建成功的can网络标号的socket文件描述符
 * @can_device: can网络标号，如can0或can1等
 * @bitrate: 要设置的can通讯的波特率
 *
 * 创建socketCAN套接字成功返回0，否则返回对应的错误码。
 * 
 * 注: 钛虎电机使用阻塞型通讯模式，使用此接口创建通讯的socketCAN套接字。
 */
int can_init_for_blk_socketcan(int *socketcan_fd, const char *can_device, unsigned int bitrate)
{
	if (NULL == socketcan_fd || NULL == can_device || bitrate == 0 || bitrate > 2000000) {
		return -1;
	}

	if (strncmp("can", can_device, 3) != 0) {
		return -2;
	}

	char shellcmd[CMDLEN] = { 0 };

	// 1. 临时禁用can网络接口，
	// "ip link set can0 down"
	int result = snprintf(shellcmd, CMDLEN, "ip link set %s down", can_device);
	if (result < 0 || result >= CMDLEN) {
		return -3;
	}
	
	//LOG_INFO("%s\n", shellcmd);
	system(shellcmd);

	
	// 2.设置can波特率为bitrate(1Mbps)
	// "ip link set can0 type can bitrate 1000000"
	result = snprintf(shellcmd, CMDLEN, "ip link set %s type can bitrate %u", can_device, bitrate);
	if (result < 0 || result >= CMDLEN) {
		return -4;
	}
	//LOG_INFO("%s\n", shellcmd);
	system(shellcmd);
	
	// 3.启用can网络接口
	// "ip link set can0 up"
	result = snprintf(shellcmd, CMDLEN, "ip link set %s up", can_device);
	if (result < 0 || result >= CMDLEN) {
		return -4;
	}
	//LOG_INFO("%s\n", shellcmd);
	system(shellcmd);

	
	// 4. 创建socket can套接字
	int fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
	if (fd < 0) {
		perror("create socket canx failed.");
		return -1;
	}

	// 5. 套接字绑定到can0端口
	struct ifreq ifr;
	strcpy(ifr.ifr_name, can_device);
	ioctl(fd, SIOCGIFINDEX, &ifr);

	struct sockaddr_can addr;
	memset(&addr, 0, sizeof(addr));
	addr.can_family = AF_CAN;
	addr.can_ifindex = ifr.ifr_ifindex;
	if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
		perror("bind failed");
		close(fd);
		return -1;
	}

	// 6. 设置can过滤规则
#if 0
	struct can_filter recv_filter;
	recv_filter.can_id = 0x222;
	recv_filter.can_mask = CAN_SFF_MASK;
	setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, &recv_filter, sizeof(recv_filter));
#endif

	// 7. 设置read、write为非阻塞方法
	//int flags;
	//flags = fcntl(fd, F_GETFL);
	//flags |= O_NONBLOCK;
	//fcntl(fd, F_SETFL, flags); 

	//return fd by socketcan_fd
	*socketcan_fd = fd;
	
	return 0;
}





/**
 * socketcan_blk_init - 对制定数量的can总线创建阻塞型socketCAN套接字，套接字绑定到制定的can网络标号，并设置设置can波特率为1Mbps。
 * @arraycans: 保存制定数量的can总线的网络标号并保存创建号的socketCAN套接字文件描述符
 * @num: 总线数量
 */
void socketcan_blk_init(blk_can_t *arraycans, int num)
{
	if (NULL == arraycans || num <= 0) {
		LOG_ERROR("arraycans is NULL or can num < 0.\n");
		exit(1);
	}

	//创建套接字文件描述符, 绑定到can的网络标号，设置波特率为1Mbps，具体can网络标号可通过命令ip link show查看
	for (int i = 0; i < num; i++) {
		int ret = can_init_for_blk_socketcan(&arraycans[i].fd, arraycans[i].canname, 1000000);
		if (ret != 0) {
			LOG_ERROR("################### ret : %d ####################\n", ret);
			exit(1);
		} else {
			printf("(%s --> %d) socketcan is created successfull. \n", arraycans[i].canname, arraycans[i].fd);
		}
	}
}





/**
 * can_up_and_set_bitrate - 设置can波特率并up。
 * @can_device: can网络标号，如can0或can1等
 * @bitrate: 要设置的can通讯的波特率
 *
 * 成功返回0，否则返回对应的错误码。
 * 
 * 注: 达妙电机控制前需要单独使用此接口设置波特率和UP对应的can。
 */
int can_up_and_set_bitrate(const char *can_device, unsigned int bitrate)
{
	if (NULL == can_device || bitrate == 0 || bitrate > 2000000) {
		return -1;
	}

	if (strncmp("can", can_device, 3) != 0) {
		return -2;
	}

	char shellcmd[CMDLEN] = { 0 };

	// 1. 临时禁用can网络接口，
	// "ip link set can0 down"
	int result = snprintf(shellcmd, CMDLEN, "ip link set %s down", can_device);
	if (result < 0 || result >= CMDLEN) {
		return -3;
	}
	
	//LOG_INFO("%s\n", shellcmd);
	system(shellcmd);

	
	// 2.设置can波特率为bitrate(1Mbps)
	// "ip link set can0 type can bitrate 1000000"
	result = snprintf(shellcmd, CMDLEN, "ip link set %s type can bitrate %u", can_device, bitrate);
	if (result < 0 || result >= CMDLEN) {
		return -4;
	}
	//LOG_INFO("%s\n", shellcmd);
	system(shellcmd);
	
	// 3.启用can网络接口
	// "ip link set can0 up"
	result = snprintf(shellcmd, CMDLEN, "ip link set %s up", can_device);
	if (result < 0 || result >= CMDLEN) {
		return -4;
	}
	//LOG_INFO("%s\n", shellcmd);
	system(shellcmd);
	
	return 0;
}
