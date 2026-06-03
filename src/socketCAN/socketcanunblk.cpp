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
#include <iostream>

#include "socketCAN/socketcanunblk.hpp"
#include "LOG/log.hpp"

#define CMDLEN 1024

/**
 * can_init_for_unblk_socketcan - 创建非阻塞通讯的socketCAN套接字，套接字绑定到can网络标号，设置波特率。
 * @socketcan_fd: 输出参数，输出创建成功的can网络标号的socket文件描述符
 * @can_device: can网络标号，如can0或can1等
 * @bitrate: 要设置的can通讯的波特率
 *
 * 创建socketCAN套接字成功返回0，否则返回对应的错误码。
 *
 * 注: EHA、EMA 两种电机使用非阻塞型通讯模式，使用此接口创建通讯的socketCAN套接字。
 */
int can_init_for_unblk_socketcan(int *socketcan_fd, const char *can_device, unsigned int bitrate)
{
    if (NULL == socketcan_fd || NULL == can_device || bitrate == 0 || bitrate > 2000000)
    {
        return -1;
    }

    if ((strncmp("can", can_device, 3) != 0) && strncmp("vcan", can_device, 4) != 0)
    {
        return -2;
    }

    char shellcmd[CMDLEN] = {0};

    // 1. 临时禁用can网络接口，
    // "ip link set can0 down"
    int result = snprintf(shellcmd, CMDLEN, "ip link set %s down", can_device);
    if (result < 0 || result >= CMDLEN)
    {
        return -3;
    }

    // LOG_INFO("%s\n", shellcmd);
    result = system(shellcmd);

    // 2.设置can波特率为bitrate(1Mbps)
    // "ip link set can0 type can bitrate 1000000"
    result = snprintf(shellcmd, CMDLEN, "ip link set %s type can bitrate %u", can_device, bitrate);
    if (result < 0 || result >= CMDLEN)
    {
        return -4;
    }
    // LOG_INFO("%s\n", shellcmd);
    result = system(shellcmd);

    // 3.启用can网络接口
    // "ip link set can0 up"
    result = snprintf(shellcmd, CMDLEN, "ip link set %s up", can_device);
    if (result < 0 || result >= CMDLEN)
    {
        return -4;
    }
    // LOG_INFO("%s\n", shellcmd);
    result = system(shellcmd);

    // 4. 创建socket can套接字
    int fd = socket(AF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0)
    {
        perror("create socket canx failed.");
        return -1;
    }

    // 5. 套接字绑定到can0端口
    struct sockaddr_can addr;
    struct ifreq ifr;

    strcpy(ifr.ifr_name, can_device);
    ioctl(fd, SIOCGIFINDEX, &ifr);

    memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
    {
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
    int flags;
    flags = fcntl(fd, F_GETFL);
    flags |= O_NONBLOCK;
    fcntl(fd, F_SETFL, flags);

    // return fd by can_devcie_fd
    *socketcan_fd = fd;

    return 0;
}

// can 套接字创建、网络标号绑定、波特率设置
void socketcan_unblk_init(unblk_can_t *arraycans, int num)
{
    if (NULL == arraycans || num <= 0)
    {
        LOG_ERROR("arraycans is NULL or can num < 0.\n");
        exit(1);
    }

    // 创建套接字文件描述符, 绑定到can的网络标号，设置波特率为1Mbps，具体can网络标号可通过命令ip link show查看
    for (int i = 0; i < num; i++)
    {
        int ret = can_init_for_unblk_socketcan(&arraycans[i].fd, arraycans[i].canname, 1000000);
        if (ret != 0)
        {
            LOG_ERROR("################### ret : %d ####################\n", ret);
            exit(1);
        }
        else
        {
            printf("(%s --> %d) socketcan is created successfull. \n", arraycans[i].canname, arraycans[i].fd);
        }
    }
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////
int can_init_for_canfd_socketcan(int *socketcan_fd, const char *can_device, unsigned int bitrate)
{
    if (NULL == socketcan_fd || NULL == can_device || bitrate == 0 || bitrate > 2000000)
    {
        return -1;
    }

    if ((strncmp("can", can_device, 3) != 0) && strncmp("vcan", can_device, 4) != 0)
    {
        return -2;
    }

    char shellcmd[CMDLEN] = {0};

    // 1. 临时禁用can网络接口，
    // "ip link set can0 down"
    int result = snprintf(shellcmd, CMDLEN, "ip link set %s down", can_device);
    if (result < 0 || result >= CMDLEN)
    {
        return -3;
    }

    // LOG_INFO("%s\n", shellcmd);
    result = system(shellcmd);

    // 2.设置can波特率为bitrate(1Mbps)
    // "ip link set can0 type can bitrate 1000000"
    result = snprintf(shellcmd, CMDLEN, "ip link set %s type can bitrate %u dbitrate 5000000 fd on", can_device, bitrate);
    if (result < 0 || result >= CMDLEN)
    {
        return -4;
    }
    // LOG_INFO("%s\n", shellcmd);
    result = system(shellcmd);

    // 3.启用can网络接口
    // "ip link set can0 up"
    result = snprintf(shellcmd, CMDLEN, "ip link set %s up", can_device);
    if (result < 0 || result >= CMDLEN)
    {
        return -4;
    }
    // LOG_INFO("%s\n", shellcmd);
    result = system(shellcmd);

    // 4. 创建socket can套接字
    int fd = socket(AF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0)
    {
        perror("create socket canx failed.");
        return -1;
    }

    int enable_canfd = -1;

    if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_canfd, sizeof(enable_canfd)))
    {
        perror("start CAN FD Failure");
        close(fd);
        return -1;
    }

    // 5. 套接字绑定到can0端口
    struct sockaddr_can addr;
    struct ifreq ifr;

    strcpy(ifr.ifr_name, can_device);
    ioctl(fd, SIOCGIFINDEX, &ifr);

    memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
    {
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
    int flags;
    flags = fcntl(fd, F_GETFL);
    flags |= O_NONBLOCK;
    fcntl(fd, F_SETFL, flags);

    // return fd by can_devcie_fd
    *socketcan_fd = fd;

    return 0;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////

/**
 *  can_bus_send - 发送CAN帧
 *  @socketcan_fd: socketCAN通信描述符
 *  @can_fd: can帧命令的canID
 *  @data: can帧发送的纯数据地址
 *  @dlc: data地址对应的数据
 ***/
int can_bus_send(int socketcan_fd, uint32_t can_id, const uint8_t *data, uint8_t dlc)
{
    struct can_frame frame;
    int nbytes;

    if (socketcan_fd < 0)
    {
        fprintf(stderr, "CAN总线未初始化\n");
        return -1;
    }
    // 填充CAN帧
    frame.can_id = can_id;
    frame.can_dlc = dlc;
    memcpy(frame.data, data, dlc);

    // 发送数据
    nbytes = write(socketcan_fd, &frame, sizeof(struct can_frame));
    if (nbytes != sizeof(struct can_frame))
    {
        perror("write");
        return -1;
    }

    return 0;
}

/**
 *  canfd_bus_send - 发送CANFD帧
 *  @socketcan_fd: socketCAN通信描述符
 *  @can_fd: can帧命令的canID
 *  @data: can帧发送的纯数据地址
 *  @dlc: data地址对应的数据
 ***/
int canfd_bus_send(int socketcan_fd, uint32_t can_id, const uint8_t *data, uint8_t dlc)
{
    // struct can_frame frame;
    struct canfd_frame frame;
    int nbytes;
    if (socketcan_fd < 0)
    {
        fprintf(stderr, "CAN总线未初始化\n");
        return -1;
    }
    // 填充CAN帧
    frame.can_id = can_id;
    frame.len = dlc;
    frame.flags = 0;

    memcpy(frame.data, data, dlc);

    // 发送数据
    nbytes = write(socketcan_fd, &frame, sizeof(struct canfd_frame));
    if (nbytes != sizeof(struct canfd_frame))
    {
        fprintf(stderr, "write error, nbytes = %d\n", nbytes);
        perror("write error");

        return -2;
    }

    return 0;
}

/**
 *  can_bus_receive - 接收can消息
 *  @socketcan_fd: socketCAN通信描述符
 *  @message: 接收的can消息填充返回
 *  @timeout: 接收消息的超时时间，单位为秒
 ***/
int can_bus_receive(int socketcan_fd, CanMessage *message, double timeout)
{
    struct can_frame frame;
    fd_set read_fds;
    struct timeval tv;
    int nbytes, ret;

    if (socketcan_fd < 0)
    {
        return -1;
    }

    // 设置超时
    tv.tv_sec = (int)timeout;
    tv.tv_usec = (int)((timeout - tv.tv_sec) * 1000000);

    // 设置文件描述符集
    FD_ZERO(&read_fds);
    FD_SET(socketcan_fd, &read_fds);

    // 等待数据
    ret = select(socketcan_fd + 1, &read_fds, NULL, NULL, &tv);

    // printf("In %s at %d line, ret = select: %d\n", __FUNCTION__, __LINE__, ret);

    if (ret < 0)
    {
        perror("select");
        return -1;
    }
    else if (ret == 0)
    {
        // printf(".");
        return 1; // 超时
    }

    // 读取数据
    nbytes = read(socketcan_fd, &frame, sizeof(struct can_frame));
    if (nbytes < 0)
    {
        perror("read");
        return -1;
    }
    else if (nbytes != sizeof(struct can_frame))
    {
        fprintf(stderr, "READ uncomplete...\n");
        return -2;
    }

    // 填充消息结构
    message->arbitration_id = frame.can_id;
    message->dlc = frame.can_dlc;
    memcpy(message->data, frame.data, frame.can_dlc);

    fprintf(stderr, "CANID:%#x, CAN data is follow:\n", frame.can_id);

    for (int i = 0; i < frame.can_dlc; i++)
    {
        fprintf(stderr, "%#04x ", frame.data[i]);
    }
    fprintf(stderr, "\n\n");

    // 获取当前时间作为时间戳
    gettimeofday(&message->timestamp, NULL);

    return 0;
}

// 关闭CAN总线
int can_bus_shutdown(int socketcan_fd)
{
    if (socketcan_fd >= 0)
    {
        close(socketcan_fd);
    }
    return 0;
}
