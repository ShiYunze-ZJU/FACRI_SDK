#ifndef SOCKETCAN_UNBLK_H
#define SOCKETCAN_UNBLK_H

#include <stdint.h>
#include <sys/time.h>

typedef struct {
	int fd; //创建的socketCAN文件描述符
	char canname[8]; //can设备对应的名称字符串
}unblk_can_t;

/**
 * can_init_for_unblk_socketcan - 创建非阻塞通讯的socketCAN套接字，套接字绑定到can网络标号，设置波特率。
 * @socketcan_fd: 输出参数，输出创建成功的can网络标号的socket文件描述符
 * @can_device: can网络标号，如can0或can1等
 * @bitrate: 要设置的can通讯的波特率
 *
 * 创建socketCAN套接字成功返回0，否则返回对应的错误码。
 * 
 * 注: EHA、EMA 使用非阻塞型通讯模式，使用此接口创建通讯的socketCAN套接字。
 */
extern int can_init_for_unblk_socketcan(int *socketcan_fd, const char *can_device, unsigned int bitrate);
extern int can_init_for_canfd_socketcan(int *socketcan_fd, const char *can_device, unsigned int bitrate);

//根据需要初始化多个非阻塞型can总线
extern void socketcan_unblk_init(unblk_can_t *arraycans, int num);


// CAN消息结构，新剑电机使用
typedef struct {
    uint32_t arbitration_id;
    uint8_t data[64];
    uint8_t dlc;
    struct timeval timestamp;
} CanMessage;


extern int can_bus_send(int socketcan_fd, uint32_t can_id, const uint8_t* data, uint8_t dlc);

extern int canfd_bus_send(int socketcan_fd, uint32_t can_id, const uint8_t* data, uint8_t dlc);

/**
 *  can_bus_receive - 接收can消息
 *  @socketcan_fd: socketCAN通信描述符
 *  @message: 接收的can消息填充返回
 *  @timeout: 接收消息的超时时间，单位为秒
 ***/
extern int can_bus_receive(int socketcan_fd, CanMessage* message, double timeout);


// 关闭CAN总线
extern int can_bus_shutdown(int socketcan_fd);

#endif
