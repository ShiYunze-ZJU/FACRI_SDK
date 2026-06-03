// SPDX-License-Identifier: MIT
/*
 * bms_protocol.c - BMS CAN 通信协议实现（YF100 电池模组）
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>

#include "BMS/BMS_protocol.hpp"

/* ============================================================================
 * 主数据结构：BMS 全部信息
 * ============================================================================
 */

/**
 * struct bms_info_protocol - 聚合所有 7 个响应帧的 BMS 数据
 *
 * 成功调用 bms_request_info() 后，本结构体将填充完整的电池参数、
 * 状态和故障标志。
 *
 * 多字节数值按主机字节序存储（CAN 负载为小端，已转换）。
 * 温度存储值为 int8_t，实际温度(℃) = 存储值 - 40。
 */
struct bms_info_protocol
{
	/* ---------- 帧 1 (0x180060F4) ---------- */
	uint16_t total_voltage;	 /* 总电压，0.1V （如 4200 → 420.0V） */
	int16_t current;		 /* 电流，0.1A，正=放电，负=充电 */
	uint8_t soc;			 /* 荷电状态，0～100% */
	uint16_t insulation_res; /* 绝缘电阻，1kΩ */
	uint8_t soh;			 /* 健康状态，0～100% */

	/* ---------- 帧 2 (0x180160F4) ---------- */
	uint16_t max_cell_voltage; /* 最大单体电压，1mV */
	uint8_t max_cell_pos;	   /* 最大电压所在位置（电芯编号） */
	uint16_t min_cell_voltage; /* 最小单体电压，1mV */
	uint8_t min_cell_pos;	   /* 最小电压所在位置 */
	uint16_t delta_voltage;	   /* 压差（最大-最小），1mV */

	/* ---------- 帧 3 (0x180260F4) ---------- */
	int8_t max_temperature;	   /* 最大温度存储值，实际 = 存储值 - 40 (℃) */
	uint8_t max_temp_pos;	   /* 最大温度传感器位置 */
	int8_t min_temperature;	   /* 最小温度存储值，实际 = 存储值 - 40 (℃) */
	uint8_t min_temp_pos;	   /* 最小温度传感器位置 */
	uint8_t delta_temperature; /* 温差，1℃（无偏移） */

	/* ---------- 帧 4 (0x180360F4) ---------- */
	uint8_t fault1;		  /* 故障列表1（总压/单体电压） */
	uint8_t fault2;		  /* 故障列表2（过流/温度） */
	uint8_t fault3;		  /* 故障列表3（低SOC/高压差） */
	uint8_t fault4;		  /* 故障列表4（充放电温度范围） */
	uint8_t fault5;		  /* 故障列表5（短路） */
	uint16_t cycle_count; /* 循环次数 */

	/* ---------- 帧 5 (0x180460F4) 需要确认 --------------------------------------------- */
	int16_t max_charge_current;		/* 最大允许充电电流，0.1A（正值） */
	int16_t max_discharge_current;	/* 最大允许放电电流，0.1A（正值） */
	uint16_t max_charge_voltage;	/* 最大允许充电电压，0.1V */
	uint16_t min_discharge_voltage; /* 最小允许放电电压，0.1V */

	/* ---------- 帧 6 (0x180560F4) ---------- */
	uint32_t accum_charge_cap;	  /* 累计充电电量，0.1kWh */
	uint32_t accum_discharge_cap; /* 累计放电电量，0.1kWh */

	/* ---------- 帧 7 (0x180660F4) ---------- */
	uint8_t charge_status; /* 充放电状态，见 enum bms_charge_status */
	uint8_t sys_status;	   /* 系统状态，见 enum bms_sys_status */
	uint8_t mosfet_status; /* MOSFET状态：bit0=驱动1，bit1=驱动2，1=闭合，0=断开 */
};

/* 内部常量 */
#define BMS_MAX_RETRIES 2  /* 每个响应帧的最大重试次数 */
#define BMS_REQ_DATA_LEN 8 /* 所有帧均为 8 字节 */

static const uint8_t bms_request_payload[BMS_REQ_DATA_LEN] = BMS_REQ_PAYLOAD_INIT;

/*
 * 字节序辅助函数：CAN 协议使用小端（最低字节在前）
 */
static inline uint16_t get_le16(const uint8_t *data, int offset)
{
	return (uint16_t)data[offset] | ((uint16_t)data[offset + 1] << 8);
}

static inline uint32_t get_le32(const uint8_t *data, int offset)
{
	return (uint32_t)data[offset] | ((uint32_t)data[offset + 1] << 8) |
		   ((uint32_t)data[offset + 2] << 16) | ((uint32_t)data[offset + 3] << 24);
}

/*
 * 帧解析器：分别解析 7 个响应帧，更新 bms_info_protocol
 */
static void parse_info1(const struct can_frame *frame, struct bms_info_protocol *info)
{
	info->total_voltage = get_le16(frame->data, 0);
	// printf("total_voltage = %#02x\n", info->total_voltage);

	info->current = (int16_t)get_le16(frame->data, 2);
	// printf("current = %#02x\n", info->current);

	info->soc = frame->data[4];
	// printf("soc = %#x\n", info->soc);

	info->insulation_res = get_le16(frame->data, 5);
	// printf("insulation = %#x\n", info->insulation_res);

	info->soh = frame->data[7];
	// printf("info->soh = %#x\n", info->soh);
}

static void parse_info2(const struct can_frame *frame, struct bms_info_protocol *info)
{
	info->max_cell_voltage = get_le16(frame->data, 0);
	info->max_cell_pos = frame->data[2];
	info->min_cell_voltage = get_le16(frame->data, 3);
	info->min_cell_pos = frame->data[5];
	info->delta_voltage = get_le16(frame->data, 6);
}

static void parse_info3(const struct can_frame *frame, struct bms_info_protocol *info)
{
	info->max_temperature = (int8_t)frame->data[0];
	info->max_temp_pos = frame->data[1];
	info->min_temperature = (int8_t)frame->data[2];
	info->min_temp_pos = frame->data[3];
	info->delta_temperature = frame->data[4];
}

static void parse_info4(const struct can_frame *frame, struct bms_info_protocol *info)
{
	info->fault1 = frame->data[0];
	info->fault2 = frame->data[1];
	info->fault3 = frame->data[2];
	info->fault4 = frame->data[3];
	info->fault5 = frame->data[4];
	/* data[5] 预留 */
	info->cycle_count = get_le16(frame->data, 6);
}

static void parse_info5(const struct can_frame *frame, struct bms_info_protocol *info)
{
	info->max_charge_current = get_le16(frame->data, 0);
	info->max_discharge_current = get_le16(frame->data, 2);
	info->max_charge_voltage = get_le16(frame->data, 4);
	info->min_discharge_voltage = get_le16(frame->data, 6);
}

static void parse_info6(const struct can_frame *frame, struct bms_info_protocol *info)
{
	info->accum_charge_cap = get_le32(frame->data, 0);
	info->accum_discharge_cap = get_le32(frame->data, 4);
}

static void parse_info7(const struct can_frame *frame, struct bms_info_protocol *info)
{
	info->charge_status = frame->data[0];
	info->sys_status = frame->data[1];
	info->mosfet_status = frame->data[2];
}

/*
 * 发送单个请求帧给 BMS
 * 返回 0 成功，-1 失败
 */
static int send_request(int sock, uint32_t req_id)
{
	struct can_frame frame;

	memset(&frame, 0, sizeof(frame));
	frame.can_id = req_id | CAN_EFF_FLAG; // #define CAN_EFF_FLAG 0x80000000U
	// frame.can_id = req_id;
	frame.can_dlc = BMS_REQ_DATA_LEN;
	memcpy(frame.data, bms_request_payload, BMS_REQ_DATA_LEN);

	// printf("Send canframe: %#08x\n", frame.can_id);
	// printf("Send data:");
	//  for (int i = 0; i < 8; i++)
	//  {
	//  	printf("%#02x ", frame.data[i]);
	//  }
	//  printf("\n\n");

	if (write(sock, &frame, sizeof(frame)) != sizeof(frame))
	{
		perror("bms: 写入请求帧失败");
		return -1;
	}
	return 0;
}

/*
 * 接收特定 ID 的响应帧
 * 返回 0 成功，-1 超时或错误
 */
static int recv_response(int sock, uint32_t expected_id, struct can_frame *frame, int timeout_ms)
{
	fd_set fds;
	struct timeval tv;
	int ret;
	int count = 100;

	while (count--)
	{

		FD_ZERO(&fds);
		FD_SET(sock, &fds);
		tv.tv_sec = timeout_ms / 1000;
		tv.tv_usec = (timeout_ms % 1000) * 1000;

		ret = select(sock + 1, &fds, NULL, NULL, &tv);
		if (ret < 0)
		{
			perror("bms: select 失败");
			return -1;
		}
		if (ret == 0)
		{
			fprintf(stderr, "bms: 等待 ID 0x%08X 超时\n", expected_id);
			return -1;
		}

		if (read(sock, frame, sizeof(struct can_frame)) != sizeof(struct can_frame))
		{
			perror("bms: 读取 CAN 帧失败");
			return -1;
		}

		/* 校验接收到的 ID 是否与期望一致（忽略 EFF 标志位） */
		if ((frame->can_id & CAN_EFF_MASK) != expected_id)
		{ // #define CAN_EFF_MASK 0x1FFFFFFFU
			// fprintf(stderr, "bms: 收到非预期的 ID 0x%08X (期望 0x%08X)\n",
			// 		(unsigned int)(frame->can_id & CAN_EFF_MASK), expected_id);
			// printf("count:%d\n", count);
			continue;
		}
		else
		{
			// printf("ooooooooooooooooooooooooooooooooooooooooooooooooooo\n");
			// printf("CanID: %#08x, Canframe data:", frame->can_id);
			// for (int i = 0; i < 8; i++)
			// {
			// 	printf("%#02x ", frame->data[i]);
			// }
			// printf("oooooooooooooooooooooooooooooooooooooooooooooooooo\n");
			return 0;
		}
	}

	return -1;
}

/*
 * 将can通信请求得到的协议值转换为物理值
 * 分辨率为0.1转换为1
 */
static void convert_protocolval2phyval(struct bms_info_protocol *info_protocol, struct bms_info_phy *info_phy)
{
	/* ---------- 帧 1 (0x180060F4) ---------- */
	info_phy->total_voltage = info_protocol->total_voltage * 0.1;
	info_phy->current = (info_protocol->current * 0.1) - 3000;
	info_phy->soc = info_protocol->soc;
	info_phy->insulation_res = info_protocol->insulation_res;
	info_phy->soh = info_protocol->soh;

	/* ---------- 帧 2 (0x180160F4) ---------- */
	info_phy->max_cell_voltage = info_protocol->max_cell_voltage;
	info_phy->max_cell_pos = info_protocol->max_cell_pos;
	info_phy->min_cell_voltage = info_protocol->min_cell_voltage;
	info_phy->min_cell_pos = info_protocol->min_cell_pos;
	info_phy->delta_voltage = info_protocol->delta_voltage;

	/* ---------- 帧 3 (0x180260F4) ---------- */
	info_phy->max_temperature = info_protocol->max_temperature - 40;
	info_phy->max_temp_pos = info_protocol->max_temp_pos;
	info_phy->min_temperature = info_protocol->min_temperature - 40;
	info_phy->min_temp_pos = info_protocol->min_temp_pos;
	info_phy->delta_temperature = info_protocol->delta_temperature;

	/* ---------- 帧 4 (0x180360F4) ---------- */
	info_phy->fault1 = info_protocol->fault1;
	info_phy->fault2 = info_protocol->fault2;
	info_phy->fault3 = info_protocol->fault3;
	info_phy->fault4 = info_protocol->fault4;
	info_phy->fault5 = info_protocol->fault5;
	info_phy->cycle_count = info_protocol->cycle_count;

	/* ---------- 帧 5 (0x180460F4) 需要确认 --------------------------------------------- */
	info_phy->max_charge_current = info_protocol->max_charge_current * 0.1;
	info_phy->max_discharge_current = info_protocol->max_discharge_current * 0.1;
	info_phy->max_charge_voltage = info_protocol->max_charge_voltage * 0.1;
	info_phy->min_discharge_voltage = info_protocol->min_discharge_voltage * 0.1;

	/* ---------- 帧 6 (0x180560F4) ---------- */
	info_phy->accum_charge_cap = info_protocol->accum_charge_cap * 0.1;
	info_phy->accum_discharge_cap = info_protocol->accum_discharge_cap * 0.1;

	/* ---------- 帧 7 (0x180660F4) ---------- */
	info_phy->charge_status = info_protocol->charge_status;
	info_phy->sys_status = info_protocol->sys_status;
	info_phy->mosfet_status = info_protocol->mosfet_status;
}

/*
 * 公开 API：bms_request_info
 */
int bms_request_info(int sock, struct bms_info_phy *info_phy, int timeout_ms)
{
	struct bms_info_protocol info_protocol;

	struct can_frame frame;
	uint32_t req_ids[] = {
		BMS_REQ_INFO1, BMS_REQ_INFO2, BMS_REQ_INFO3,
		BMS_REQ_INFO4, BMS_REQ_INFO5, BMS_REQ_INFO6,
		BMS_REQ_INFO7};
	uint32_t rsp_ids[] = {
		BMS_RSP_INFO1, BMS_RSP_INFO2, BMS_RSP_INFO3,
		BMS_RSP_INFO4, BMS_RSP_INFO5, BMS_RSP_INFO6,
		BMS_RSP_INFO7};
	void (*parsers[])(const struct can_frame *, struct bms_info_protocol *) = {
		parse_info1, parse_info2, parse_info3,
		parse_info4, parse_info5, parse_info6,
		parse_info7};
	int i, retries, ret;

	memset(&info_protocol, 0, sizeof(info_protocol));

	for (i = 0; i < 7; i++)
	{
		retries = 0;
		do
		{
			// printf("i = %d\n", i);
			if (send_request(sock, req_ids[i]) < 0)
			{
				ret = -1;
				break;
			}

			ret = recv_response(sock, rsp_ids[i], &frame, timeout_ms);
			if (ret == 0)
			{
				parsers[i](&frame, &info_protocol);
				break;
			}
			retries++;
		} while (retries <= BMS_MAX_RETRIES);

		if (ret != 0)
		{
			fprintf(stderr, "bms: 获取响应 0x%08X 失败，已重试 %d 次\n",
					rsp_ids[i], retries);
			return -1;
		}

		// printf("i++......\n");
	}

	convert_protocolval2phyval(&info_protocol, info_phy);

	return 0;
}

/*
 * 公开 API：bms_print_info
 */
void bms_print_info(const struct bms_info_phy *info)
{
	printf("\n========== BMS 信息 ==========\n");
	printf("总电压:               %.1f V\n", info->total_voltage);
	printf("电流:                 %.1f A  (%s)\n",
		   info->current,
		   info->current > 0 ? "放电" : (info->current < 0 ? "充电" : "静置"));
	printf("SOC:                  %d %%\n", info->soc);
	printf("SOH:                  %d %%\n", info->soh);
	printf("绝缘电阻:             %d kΩ\n\n", info->insulation_res);

	printf("最高单体电压:         %d mV (位置 %d)\n",
		   info->max_cell_voltage, info->max_cell_pos);
	printf("最低单体电压:         %d mV (位置 %d)\n",
		   info->min_cell_voltage, info->min_cell_pos);
	printf("压差:                 %d mV\n\n", info->delta_voltage);

	printf("最高温度:             %d °C (位置 %d)\n",
		   info->max_temperature, info->max_temp_pos);
	printf("最低温度:             %d °C (位置 %d)\n",
		   info->min_temperature, info->min_temp_pos);
	printf("温差:                 %d °C\n\n", info->delta_temperature);

	printf("循环次数:             %d\n\n", info->cycle_count);

	printf("最大允许充电电流:     %.1f A\n", info->max_charge_current);
	printf("最大允许放电电流:     %.1f A\n", info->max_discharge_current);
	printf("最大允许充电电压:     %.1f V\n", info->max_charge_voltage);
	printf("最小允许放电电压:     %.1f V\n\n", info->min_discharge_voltage);

	printf("累计充电电量:         %.1f kWh\n", info->accum_charge_cap);
	printf("累计放电电量:         %.1f kWh\n\n", info->accum_discharge_cap);

	printf("充放电状态:           %d ", info->charge_status);
	switch (info->charge_status)
	{
	case BMS_STATUS_IDLE:
		printf("(静置)\n");
		break;
	case BMS_STATUS_CHARGING:
		printf("(充电)\n");
		break;
	case BMS_STATUS_DISCHARGING:
		printf("(放电)\n");
		break;
	default:
		printf("(未知)\n");
		break;
	}

	printf("系统状态:             %d ", info->sys_status);
	switch (info->sys_status)
	{
	case BMS_SYS_CHARGE_ONLY:
		printf("(仅允许充电)\n");
		break;
	case BMS_SYS_DISCHARGE_ONLY:
		printf("(仅允许放电)\n");
		break;
	case BMS_SYS_CHARGE_DISCHARGE:
		printf("(允许充放电)\n");
		break;
	case BMS_SYS_DISABLE:
		printf("(禁止充放电)\n");
		break;
	default:
		printf("(未知)\n");
		break;
	}

	printf("MOSFET 状态:          0x%02X (驱动1 %s, 驱动2 %s)\n\n",
		   info->mosfet_status,
		   (info->mosfet_status & 0x01) ? "闭合" : "断开",
		   (info->mosfet_status & 0x02) ? "闭合" : "断开");

	printf("故障寄存器:\n");
	printf("  Fault1 (电压类):    0x%02X\n", info->fault1);
	printf("  Fault2 (电流/温度): 0x%02X\n", info->fault2);
	printf("  Fault3 (SOC/压差):  0x%02X\n", info->fault3);
	printf("  Fault4 (温度范围):  0x%02X\n", info->fault4);
	printf("  Fault5 (短路):      0x%02X\n", info->fault5);
	printf("=====================================\n");
}
