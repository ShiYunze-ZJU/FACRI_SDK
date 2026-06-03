#ifndef SOCKETCAN_BLK_H
#define SOCKETCAN_BLK_H

#define CMDLEN 64

typedef struct {
	int fd; //创建的socketCAN文件描述符
	char canname[8]; //can设备对应的名称字符串
}blk_can_t;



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
extern int can_init_for_blk_socketcan(int *socketcan_fd, const char *can_device, unsigned int bitrate);






/**
 * socketcan_blk_init - 对制定数量的can总线创建阻塞型socketCAN套接字，套接字绑定到制定的can网络标号，并设置设置can波特率为1Mbps。
 * @arraycans: 保存制定数量的can总线的网络标号并保存创建号的socketCAN套接字文件描述符
 * @num: 总线数量
 */
extern void socketcan_blk_init(blk_can_t *arraycans, int num);





/**
 * can_up_and_set_bitrate - 设置can波特率并up。
 * @can_device: can网络标号，如can0或can1等
 * @bitrate: 要设置的can通讯的波特率
 *
 * 成功返回0，否则返回对应的错误码。
 * 
 * 注: 达妙电机控制前需要单独使用此接口设置波特率和UP对应的can。
 */
extern int can_up_and_set_bitrate(const char *can_device, unsigned int bitrate);

#endif
