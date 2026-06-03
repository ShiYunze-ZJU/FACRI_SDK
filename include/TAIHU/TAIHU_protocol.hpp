#ifndef TAIHU_PROTOCOL_HPP
#define TAIHU_PROTOCOL_HPP

#include <vector>
#include <iostream>
#include <cstring>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <chrono>
#include <fcntl.h>
#include <errno.h>
#include <stdio.h>
#include <math.h>
#include <memory>


#define DEFAULT_TIMEOUT_MS 5000

// 常用索引 (16位，文档中是16进制，这里用十进制)
#define INDEX_CONTROLWORD 0x6040
#define INDEX_STATUSWORD 0x6041
#define INDEX_MODES_OPERATION 0x6060
#define INDEX_MODES_DISPLAY 0x6061
#define INDEX_TARGET_POSITION 0x607A
#define INDEX_ACTUAL_POSITION 0x6064
#define INDEX_ACTUAL_VELOCITY 0x606C
#define INDEX_ACTUAL_CURRENT 0x6078
#define INDEX_TARGET_VELOCITY 0x60FF
#define INDEX_PROFILE_VELOCITY 0x6081
#define INDEX_PROFILE_ACC 0x6083
#define INDEX_PROFILE_DEC 0x6084
#define INDEX_TARGET_TORQUE 0x6071
#define INDEX_MAX_TORQUE 0x6072

// 常用 SDO 命令字 (CS)
#define SDO_READ_REQUEST 0x40
#define SDO_WRITE_1BYTE_REQUEST 0x2F
#define SDO_WRITE_2BYTE_REQUEST 0x2B
#define SDO_WRITE_4BYTE_REQUEST 0x23
#define SDO_WRITE_RESPONSE_OK 0x60
#define SDO_READ_RESPONSE_1BYTE 0x4F
#define SDO_READ_RESPONSE_2BYTE 0x4B
#define SDO_READ_RESPONSE_4BYTE 0x43
#define SDO_ERROR_RESPONSE 0x80

// 模式定义






namespace th
{

typedef enum
{
	MODE_PROFILE_POSITION = 1,
	MODE_VELOCITY = 2,
	MODE_PROFILE_VELOCITY = 3,
	MODE_PROFILE_TORQUE = 4,
	MODE_CYCLIC_SYNC_POSITION = 8,
	MODE_CYCLIC_SYNC_VELOCITY = 9,
	MODE_CYCLIC_SYNC_TORQUE = 10
} ControlMode;

typedef struct
{
	uint16_t status_word;
	int32_t actual_position;
	int32_t actual_velocity;
	bool target_reached;
	bool fault;

} ServoStatus;

// 状态机的定义结构体
enum ControlState
{
	INITIAL,
	SWITCH_ON_NOT_ENABLE,
	JOINT_ENABLE,
	CONTROL,
	STOP
};

// 定义全局变量
inline ControlState current_state = INITIAL;

inline std::vector<int> node_ids_left;
inline std::vector<int> node_ids_rigt;
inline std::vector<int> data_ids_left;
inline std::vector<int> data_ids_rigt;

inline double PI = 3.14159265358979323846;
inline int PULSES_PER_REVOLUTION = 65536;

inline std::vector<double> CURRENT_RATIO = {6.1, 6.1, 5.0, 5.0, 5.0, 5.0, 3.6, 6.1, 6.1, 5.0, 5.0, 5.0, 5.0, 3.6};
// 定义一个结构体用来存放tpdo返回的数据

struct TPDOData
{
	uint16_t status_word;     // 电机状态字，包含电机状态、故障信息等
	int32_t current_velocity; // 当前速度反馈信息, 单位为rps，没有转化成弧度/s
	int32_t current_position; // 当前位置反馈信息, 单位为脉冲
	int16_t current_temp;
	int16_t current_electricity;
	uint16_t current_voltage;
	double timestamp;
	bool data_ready_velocity; // 数据是否就绪
	bool data_ready_position;
	bool data_ready_temp;
	bool data_ready_electricity;
	bool data_ready_voltage;

	TPDOData(){
		status_word = 0;
		current_velocity = 0;
		current_position = 0;
		current_temp = 0;
		current_electricity = 0;
		current_voltage = 0;
		timestamp = 0.0;
		data_ready_velocity = false;
		data_ready_position = false;
		data_ready_temp = false;
		data_ready_electricity = false;
		data_ready_voltage = false;
	}
};
// 存储每个从节点的解析信息
// 存储每个motor_id对应的TPDOData
inline std::unordered_map<int, TPDOData> tpdo_data;  


class NMT
{
public:
	NMT(int socket) : socket_(socket) {}

	void joint_online_simple_check()
	{
		struct can_frame msg;
		msg.can_dlc = 2;
		msg.can_id = 0x000;
		msg.data[0] = 0x82;
		msg.data[1] = 0x00;
		write(socket_, &msg, sizeof(struct can_frame));
	}

	/* 检查在线路上的CAN 节点并返回id */
	std::vector<int> get_joint_online_check()
	{
		std::vector<int> node_ids; // 存储所有在线节点的ID

		struct can_frame msg;
		msg.can_dlc = 2;
		msg.can_id = 0x000;
		msg.data[0] = 0x82; //MNT报文，0x82代表复位通信，data[1]为0，代表对总线上的所有设备寻址。
		msg.data[1] = 0x00;
		ssize_t nbytes = write(socket_, &msg, sizeof(struct can_frame)); //发送can总线寻址命令, 具体见手册第11页，NMT报文结构

		// 设置超时来接收多个节点响应
		struct can_frame response;
		fd_set rfds;
		struct timeval tv;
		tv.tv_sec = 2; // 2秒超时
		tv.tv_usec = 0;

		// 使用select来等待响应
		while (true)
		{
			FD_ZERO(&rfds);
			FD_SET(socket_, &rfds);

			int ret = select(socket_ + 1, &rfds, NULL, NULL, &tv);
			if (ret < 0)
			{
				std::cerr << "Error in select(): " << strerror(errno) << std::endl;
				break;
			}
			else if (ret == 0)
			{
				std::cout << "Timeout reached, stopping node detection." << std::endl;
				break; // 超时，结束接收
			}

			// 接收数据帧
			int nbytes = read(socket_, &response, sizeof(struct can_frame));
			if (nbytes < 0)
			{
				std::cerr << "Error reading CAN frame: " << strerror(errno) << std::endl;
				break;
			}

			// 检查是否是在线节点的响应,从站以“监督时间”周期性的发送报文到主站,具体看手册第9页，心跳报文
			if ((response.can_id >= 0x701) && (response.can_id <= 0x714))
			{
				int nodeID = response.can_id - 0x700; // 获取节点ID（低11位）
				int dataID = response.can_id - 0x701;

				// 判断该 nodeID 是否已存在于 node_ids 中
				if (std::find(node_ids.begin(), node_ids.end(), nodeID) == node_ids.end())
				{
					// 保存上线的节点号
					node_ids.push_back(nodeID);

					// 检查当前节点是否已经存在于tpdo_data中
					if (tpdo_data.find(dataID) == tpdo_data.end())
					{
						// 如果该节点尚未存在，则为该节点初始化数据
						tpdo_data[dataID] = TPDOData();
					}

					std::cout << "Node " << nodeID << " is online." << std::endl;
				}
			}
		}

		return node_ids; // 返回所有在线节点的ID列表
	}

	void send_NMT(int state, int node_id)
	{
		struct can_frame msg;
		msg.can_id = 0x000;
		msg.can_dlc = 2;
		msg.data[0] = state;
		msg.data[1] = node_id;
		if (state == 0x01) // xiaomi: 开启远程节点
		{
			current_state = SWITCH_ON_NOT_ENABLE;
			ssize_t nbytes = write(socket_, &msg, sizeof(struct can_frame));
		}
		if (state == 0x02) // xiaomi: 关闭远程节点
		{
			current_state = STOP;
			ssize_t nbytes = write(socket_, &msg, sizeof(struct can_frame));
		}
	}

private:
	int socket_;
};

class SYNC
{
public:
	SYNC(int socket) : socket_(socket) {}
	void send_SYNC()
	{
		if (current_state != STOP)
		{
			struct can_frame msg;
			msg.can_dlc = 0;
			msg.can_id = 0x80;
			write(socket_, &msg, sizeof(struct can_frame));
		}
		else
		{
			printf("current_state = STOP!");
			return;
		}
	}

private:
	int socket_;
};

class SDO
{
public:
	SDO(int socket) : socket_(socket) {}

	// 2025年12月24日，SDO协议，发送读命令，要读什么数据，要根据要读的数据的索引先发读数据的命令请求
	// 位置对应的索引为0x6064, 速度对应的索引为0x606C, 状态字对应的索引为0x6041
	int ReadCommandSDO(uint8_t node_id, uint16_t index)
	{
		struct can_frame msg;
		msg.can_dlc = 8;
		msg.can_id = 0x600 + node_id; // SDO 发送帧的帧ID：0x600+$NODEID
		msg.data[0] = 0x40;			  // CS命令符，0X40代表请求读取
		msg.data[1] = index & 0xFF;
		msg.data[2] = (index >> 8) & 0xFF;
		msg.data[3] = 0x00;
		msg.data[4] = 0x00;
		msg.data[5] = 0x00;
		msg.data[6] = 0x00;
		msg.data[7] = 0x00;

		return write(socket_, &msg, sizeof(struct can_frame));
	}

	// 2025年12月24日，读取bytes_total个字节的目标反馈数据，读取can帧后对比反馈的索引、反馈的字节总数是否和
	// 预期一致
	int ReadDataSDO(uint8_t node_id, uint16_t index, int bytes_total, uint32_t *data)
	{
		uint16_t expected_id = 0x580 + node_id;
		struct can_frame response;
		int fail_count = 0; // 记录连续失败的次数
		int expected_cs = -1;

		if (NULL == data)
		{
			printf("ERROR, argument data pointer is NULL!\n");
			return -1;
		}

		if (bytes_total <= 0 || bytes_total > 4)
		{
			printf("Read total data is invalid, right range is [1,4].\n");
			return -2;
		}

		switch (bytes_total)
		{
		case 1:
			expected_cs = 0x4F;
			break;
		case 2:
			expected_cs = 0x4B;
			break;
		case 3:
			return -2;
		case 4:
			expected_cs = 0x43;
			break;
		default:
			return -3;
		}

		while (fail_count < 15)
		{
			//read如果有问题，替换为can_receive_frame(struct can_frame *frame, int timeout_ms)试试
			//代码已写好，可以注释read，打开下面/**/
			// int bytes_read = read(socket_, &response, sizeof(struct can_frame));

			// // 如果读取失败
			// if (bytes_read <= 0)
			// {
			// 	printf("Failed to read CAN frame.");
			// 	return -1;
			// }

			
			if (can_receive_frame(&response, 2) != 1) {
				fail_count++;
				continue;
			}
			

			uint16_t ack_index = response.data[1] | (response.data[2] << 8);

			// 如果收到了符合条件的反馈消息
			if ((response.can_id == expected_id) && (response.data[0] == expected_cs) && (ack_index == index))
			{
				if (bytes_total == 4)
				{
					*data = response.data[4] | (response.data[5] << 8) | (response.data[6] << 16) | (response.data[7] << 24);
				}
				else if (bytes_total == 2)
				{
					*data = response.data[4] | (response.data[5] << 8);
				}
				else
				{
					*data = response.data[4];
				}

				return 0;

			} else {
				//printf("Received invalid response from node %d\n", node_id);
				fail_count++;
			}
		}

		printf("Read 10 counts, There is no your data...\n");

		return -4;
	}

	// 使用SDO报文来写对象，并等待反馈确认
	void WriteSDO(uint8_t node_id, uint16_t index, uint8_t sub_index, uint32_t data, uint8_t data_length)
	{
		if (current_state != STOP)
		{
			struct can_frame msg = {};
			msg.can_dlc = 8;
			msg.can_id = node_id + 0x600;
			if (data_length == 4)
			{
				msg.data[0] = 0x23;
			}
			else if (data_length == 3) // 协议中没有3个字节
			{
				msg.data[0] = 0x27;
			}
			else if (data_length == 2)
			{
				msg.data[0] = 0x2B;
			}
			else if (data_length == 1)
			{
				msg.data[0] = 0x2F;
			}
			else
			{
				printf("Unsupported data length: %d", data_length);
				return; // 返回false以指示错误
			}
			msg.data[1] = index & 0xFF;
			msg.data[2] = (index >> 8) & 0xFF;
			msg.data[3] = sub_index;
			memcpy(&msg.data[4], &data, data_length);

			// debug print can frame
			// fprintf(stderr, "-------- WriteSDO frame's data as follow ------------\n");
			// for(int i = 0; i < 4 + data_length; i++) {
			//	fprintf(stderr, "%#04x ", msg.data[i]);
			// }
			// fprintf(stderr, "\n\n");

			write(socket_, &msg, sizeof(struct can_frame));
		}
		else
		{
			printf("current_state = STOP!");
			return;
		}
	}

	bool checkResponse(uint8_t node_id)
	{
		uint16_t expected_id = 0x580 + node_id;
		struct can_frame response;
		int fail_count = 0; // 记录连续失败的次数

		while (fail_count < 3)
		{
			int bytes_read = read(socket_, &response, sizeof(struct can_frame));

			// 如果读取失败
			if (bytes_read <= 0)
			{
				printf("Failed to read CAN frame.");
				return false;
			}

			// 如果收到了符合条件的反馈消息
			if (response.can_id == expected_id)
			{
				return true; // 成功响应
			}
			else
			{
				printf("Received invalid response from node %d", node_id);
				fail_count++; // 增加失败计数
			}
		}

		// 如果连续3次没有收到有效的CAN报文
		printf("No valid response received from node %d after 3 attempts", node_id);
		return false;
	}

	/**
	 * 接收 CAN 帧（带超时）
	 */
	int can_receive_frame(struct can_frame *frame, int timeout_ms)
	{
		fd_set read_set;
		struct timeval timeout;

		FD_ZERO(&read_set);
		FD_SET(socket_, &read_set);

		timeout.tv_sec = timeout_ms / 1000;
		timeout.tv_usec = (timeout_ms % 1000) * 1000;

		int ret = select(socket_ + 1, &read_set, NULL, NULL, &timeout);
		if (ret < 0)
		{
			perror("Select error");
			return -1;
		}
		else if (ret == 0)
		{
			return 0; // 超时
		}

		// 有数据可读
		int bytes_read = read(socket_, frame, sizeof(struct can_frame));
		if (bytes_read != sizeof(struct can_frame))
		{
			perror("CAN read incomplete");
			return -1;
		}

		return 1;
	}

	/**
	 * 发送 CAN 帧
	 */
	int can_send_frame(uint32_t can_id, uint8_t *data, uint8_t len)
	{
		struct can_frame frame;

		frame.can_id = can_id;
		frame.can_dlc = len;
		memcpy(frame.data, data, len);

		int bytes_sent = write(socket_, &frame, sizeof(frame));
		if (bytes_sent != sizeof(frame))
		{
			perror("CAN send failed");
			return -1;
		}

		return 0;
	}

private:
	int socket_;
};

class PDO
{
public:
	// 使用PDO时，要通过SDO配置
	PDO(std::shared_ptr<SDO> sdo, int socket) : sdo(sdo), socket_(socket) {}
	
	// TPDO
	void communication_TPDO1(uint8_t node_id, uint8_t transmission_type)
	{
		// 使用 SDO 写入 TPDO1 通讯参数
		uint16_t cob_id = node_id + 0x180; //TPDO1映射后的通信帧ID为0x180+node_id, 具体看手册第7页
		// uint32_t sdo_id = cob_id + 0x420; //tpdo1的cob_id一般是0x180+node_id
		sdo->WriteSDO(node_id, 0x1800, 0x01, cob_id, 4);
		sdo->WriteSDO(node_id, 0x1800, 0x02, transmission_type, 1); // 默认1
		return;
	}

	void mapping_TPDO1(uint8_t node_id, uint8_t sub_index, uint32_t object)
	{
		// 使用 SDO 写入 TPDO1 映射参数
		// uint32_t sdo_id = cob_id + 0x420; //tpdo1的cob_id一般是0x180+node_id
		sdo->WriteSDO(node_id, 0x1A00, sub_index, object, 4);
		return;
	}


	void communication_TPDO2(uint8_t node_id, uint8_t transmission_type)
	{
		// 使用 SDO 写入 TPDO2 通讯参数
		uint16_t cob_id = 0x280 + node_id; //TPDO1映射后的通信帧ID为0x280+node_id, 具体看手册第7页
		// uint16_t sdo_id = node_id + 0x600;
		// uint32_t sdo_id = cob_id + 0x320; //tpdo2的cob_id一般是0x280+node_id
		sdo->WriteSDO(node_id, 0x1801, 0x01, cob_id, 2);
		sdo->WriteSDO(node_id, 0x1801, 0x02, transmission_type, 1); // 默认1
		return;
	}


	void mapping_TPDO2(uint8_t node_id, uint8_t sub_index, uint32_t object)
	{
		// 使用 SDO 写入 TPDO2 映射参数
		// uint32_t sdo_id = cob_id + 0x320; //tpdo1的cob_id一般是0x180+node_id
		sdo->WriteSDO(node_id, 0x1A01, sub_index, object, 4);
		return;
	}
	void communication_TPDO3(uint8_t node_id, uint8_t transmission_type)
	{
		// 使用 SDO 写入 TPDO3 通讯参数
		uint16_t cob_id = 0x380 + node_id;  //TPDO1映射后的通信帧ID为0x380+node_id, 具体看手册第7页
		// uint16_t sdo_id = node_id + 0x600;
		// uint32_t sdo_id = cob_id + 0x320; //tpdo2的cob_id一般是0x280+node_id
		sdo->WriteSDO(node_id, 0x1802, 0x01, cob_id, 2);
		sdo->WriteSDO(node_id, 0x1802, 0x02, transmission_type, 1); // 默认1
		return;
	}
	void mapping_TPDO3(uint8_t node_id, uint8_t sub_index, uint32_t object)
	{
		// 使用 SDO 写入 TPDO3 映射参数
		// uint32_t sdo_id = cob_id + 0x320; //tpdo1的cob_id一般是0x180+node_id
		sdo->WriteSDO(node_id, 0x1A02, sub_index, object, 4);
		return;
	}
	// RPDO
	void communication_RPDO1(uint8_t node_id, uint8_t transmission_type)
	{
		// 使用 SDO 写入 RPDO1 通讯参数
		uint16_t cob_id = node_id + 0x200;  // RPDO1映射后的通信帧ID为0x200+node_id, 具体看手册第8页
		// uint16_t sdo_id = cob_id + 0x400; //rpdo1的cob_id一般是0x200+node_id
		sdo->WriteSDO(node_id, 0x1400, 0x01, cob_id, 2);
		sdo->WriteSDO(node_id, 0x1400, 0x02, transmission_type, 1); // 写入传输类型
		return;
	}
	void mapping_RPDO1(uint8_t node_id, uint8_t sub_index, uint32_t object)
	{
		// 使用 SDO 写入 RPDO1 映射参数
		sdo->WriteSDO(node_id, 0x1600, sub_index, object, 4);
		return;
	}
	void communication_RPDO2(uint8_t node_id, uint8_t transmission_type)
	{
		// 使用 SDO 写入 RPDO2 通讯参数
		uint16_t cob_id = 0x300 + node_id; // RPDO2映射后的通信帧ID为0x300+node_id, 具体看手册第8页
		// uint32_t sdo_id = cob_id + 0x300; //rpdo2的cob_id一般是0x300+node_id
		sdo->WriteSDO(node_id, 0x1401, 0x01, cob_id, 2);
		sdo->WriteSDO(node_id, 0x1401, 0x02, transmission_type, 1); // 写入传输类型
		return;
	}
	void mapping_RPDO2(uint8_t node_id, uint8_t sub_index, uint32_t object)
	{
		// 使用 SDO 写入 RPDO2 映射参数
		// struct can_frame sdo_message;
		// uint32_t sdo_id = cob_id + 0x400; //rpdo2的cob_id一般是0x300+node_id
		sdo->WriteSDO(node_id, 0x1601, sub_index, object, 4);
		return;
	}

	// 发送 RPDO 报文，主 -> 从设备
	// 控制速度，参数为控制字和目标速度，6040h和60FFh，data1是6040的值，为控制字；data2是60FF的值，为目标速度
	void send_RPDO1(uint8_t node_id, uint16_t data1, uint32_t data2)
	{
		struct can_frame msg;
		msg.can_id = node_id + 0x200;
		msg.can_dlc = 6;
		msg.data[1] = (data1 >> 8 & 0xFF);
		msg.data[0] = (data1 & 0xFF);

		msg.data[5] = (data2 >> 24) & 0xFF;
		msg.data[4] = (data2 >> 16 & 0xFF);
		msg.data[3] = (data2 >> 8 & 0xFF);
		msg.data[2] = (data2 & 0xFF);
		write(socket_, &msg, sizeof(struct can_frame));
		return;
	}

	// 控制位置, 参数为操作字和目标位置，参数data1是0x6040的值，为控制字；data2是0x607A的值，为目标位置
	void send_RPDO2(uint8_t node_id, uint16_t data1, uint32_t data2)
	{
		struct can_frame msg;
		msg.can_id = node_id + 0x300;  // RPDO2 通讯映射的CAN帧为0X300+node_id
		msg.can_dlc = 6;
		msg.data[1] = (data1 >> 8 & 0xFF);
		msg.data[0] = (data1 & 0xFF);

		msg.data[5] = (data2 >> 24) & 0xFF;
		msg.data[4] = (data2 >> 16 & 0xFF);
		msg.data[3] = (data2 >> 8 & 0xFF);
		msg.data[2] = (data2 & 0xFF);
		write(socket_, &msg, sizeof(struct can_frame));
		return;
	}


	// void send_TPDO2(uint8_t node_id)
	// {
	// 	struct can_frame msg;
	// 	msg.can_id = 0x280 + node_id;
	// }

	// 解析 TPDO 报文（从设备 -> 主)
	void read_TPDO(const struct can_frame &TPDO_msg)
	{
		// ROS_INFO("TPDO_msg.can_id:%d",TPDO_msg.can_id);
		// TPDO1,映射的为状态字data[1]data[0]和当前速度data[5]data[4]data[3]data[2]
		if (TPDO_msg.can_id > 0x180 && TPDO_msg.can_id <= 0x18E)
		{
			uint8_t motor_id = TPDO_msg.can_id - 0x180;
			uint16_t statusword = (TPDO_msg.data[1] << 8) | TPDO_msg.data[0];                   
  			tpdo_data[motor_id].status_word = statusword;
			// 解析速度反馈信息
			int32_t current_velocity = (TPDO_msg.data[5] << 24) | (TPDO_msg.data[4] << 16) | (TPDO_msg.data[3] << 8) | (TPDO_msg.data[2]);
			tpdo_data[motor_id].current_velocity = current_velocity;
			
			tpdo_data[motor_id].data_ready_velocity = true;
			// std::cout << "current_velocity: " << current_velocity << std::endl;
			return;
		} // TPDO2,映射为当前位置data[3][2][1][0]和当前温度data[7][6][5][4]
		else if (TPDO_msg.can_id > 0x280 && TPDO_msg.can_id <= 0x28E)
		{
			uint8_t motor_id = TPDO_msg.can_id - 0x280; // 从0开始
			int32_t current_position = (TPDO_msg.data[3] << 24) | (TPDO_msg.data[2] << 16) | (TPDO_msg.data[1] << 8) | (TPDO_msg.data[0]);
			// 脉冲转弧度
			tpdo_data[motor_id].current_position = current_position; 
			//(current_position / (PULSES_PER_REVOLUTION / (2.0 * M_PI)) / MECHANICAL_RATIO[motor_id]);
			tpdo_data[motor_id].data_ready_position = true;
			// ROS_INFO("current_position:%d",current_position);

			tpdo_data[motor_id].current_temp = (TPDO_msg.data[7] << 24) | (TPDO_msg.data[6] << 16) | (TPDO_msg.data[5] << 8) | (TPDO_msg.data[4]);
			tpdo_data[motor_id].data_ready_temp = true;
			// std::cout << "current_temp: " << tpdo_data[motor_id].current_temp << "position: " << tpdo_data[motor_id].current_position << std::endl;
			// tpdo_data[motor_id].timestamp = ros::Time::now().toSec();  //xiaomi
			return;
		} // TPDO3, 映射为当前总线电压data[3][2][1][0]、电流data[7][6][5][4]
		else if (TPDO_msg.can_id > 0x380 && TPDO_msg.can_id <= 0x38E)
		{
			uint8_t motor_id = TPDO_msg.can_id - 0x380; // 从0开始
			int32_t current_voltage = (TPDO_msg.data[3] << 24) | (TPDO_msg.data[2] << 16) | (TPDO_msg.data[1] << 8) | (TPDO_msg.data[0]);
			// 脉冲转弧度
			tpdo_data[motor_id].current_voltage = current_voltage;
			tpdo_data[motor_id].data_ready_voltage = true;
			// ROS_INFO("current_position:%d",current_position);
			int16_t electricity = (TPDO_msg.data[7] << 24) | (TPDO_msg.data[6] << 16) | (TPDO_msg.data[5] << 8) | (TPDO_msg.data[4]);
			tpdo_data[motor_id].current_electricity = electricity * CURRENT_RATIO[motor_id];
			tpdo_data[motor_id].data_ready_electricity = true;
			return;
		}
		else
		{
			// printf("NOT A VALID COB-ID FOR TPDO");
			return;
		}
	}

	// 获取解析后的 TPDO 数据
	const TPDOData &getTPDOData(uint8_t index) const
	{
		return tpdo_data[index];
	}

	// 2025年12月25日，TPDO1使用pdo_remapp_for_nodeid方法已映射，用来读取状态字和当前速度，此处可不用再次调用
	void start_TPDO1(uint8_t node_id)
	{
		uint16_t cob_id = 0x180 + node_id;
		sdo->WriteSDO(node_id, 0x1800, 01, cob_id, 4);
		return;
	}

	// 2025年12月25日，RPDO1使用pdo_remapp_for_nodeid方法已映射，用来控制速度，此处可不用再次调用
	void start_RPDO1(uint8_t node_id)
	{
		uint16_t cob_id = 0x200 + node_id;
		sdo->WriteSDO(node_id, 0x1400, 01, cob_id, 4);
		return;
	}

	// 2025年12月25日，TPDO2使用pdo_remapp_for_nodeid方法已映射，用来读取当前温度和位置，此处可不用再次调用
	void start_TPDO2(uint8_t node_id)
	{
		uint16_t cob_id = 0x280 + node_id;
		sdo->WriteSDO(node_id, 0x1801, 01, cob_id, 4);
		return;
	}

	// 2025年12月25日，RPDO1使用pdo_remapp_for_nodeid方法已映射，用来控制位置，此处可不用再次调用
	void start_RPDO2(uint8_t node_id)
	{
		uint16_t cob_id = 0x300 + node_id;
		sdo->WriteSDO(node_id, 0x1401, 01, cob_id, 4);
		return;
	}

	// 2025年12月25日，RPDO1使用pdo_remapp_for_nodeid方法已映射，用来读取当前总线电压和电流，此处可不用再次调用
	void start_TPDO3(uint8_t node_id)
	{
		uint16_t cob_id = 0x380 + node_id;
		sdo->WriteSDO(node_id, 0x1802, 01, cob_id, 4);
		return;
	}

	void close_TPDO1(uint8_t node_id)
	{
		uint32_t cob_id = (0x8000 << 16) | (0x180 + node_id);
		sdo->WriteSDO(node_id, 0x1800, 01, cob_id, 4);
		return;
	}

	void close_TPDO3(uint8_t node_id)
	{
		uint32_t cob_id = (0x8000 << 16) | (0x380 + node_id);
		sdo->WriteSDO(node_id, 0x1802, 01, cob_id, 4);
		return;
	}

private:
	std::shared_ptr<SDO> sdo;
	int socket_;
};




}
#endif
