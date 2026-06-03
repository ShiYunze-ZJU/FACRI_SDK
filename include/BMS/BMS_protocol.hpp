
/* SPDX-License-Identifier: MIT */
/*
 * bms_protocol.h - BMS CAN 通信协议（YF100 电池模组保护板）
 *
 * 基于《机器人项目电池模组保护板通信协议v2.0》/ YF100 BMS V1.0
 * 采用应答式通信，CAN扩展帧，波特率 1Mbps
 */

#ifndef _BMS_PROTOCOL_HPP
#define _BMS_PROTOCOL_HPP

#include <stdint.h>

/* ============================================================================
 * CAN ID 定义（请求/响应）
 * ============================================================================
 */

/* 请求帧 ID（外部设备发送给 BMS） */
#define BMS_REQ_INFO1           0x1800F460
#define BMS_REQ_INFO2           0x1801F460
#define BMS_REQ_INFO3           0x1802F460
#define BMS_REQ_INFO4           0x1803F460
#define BMS_REQ_INFO5           0x1804F460
#define BMS_REQ_INFO6           0x1805F460
#define BMS_REQ_INFO7           0x1806F460

/* 响应帧 ID（BMS 发送给外部设备） */
#define BMS_RSP_INFO1           0x180060F4
#define BMS_RSP_INFO2           0x180160F4
#define BMS_RSP_INFO3           0x180260F4
#define BMS_RSP_INFO4           0x180360F4
#define BMS_RSP_INFO5           0x180460F4
#define BMS_RSP_INFO6           0x180560F4
#define BMS_RSP_INFO7           0x180660F4

/* 固定的请求数据负载：ASCII "PCM" + 0 填充（8 字节） */
#define BMS_REQ_PAYLOAD_INIT    {0x50, 0x43, 0x4D, 0x00, 0x00, 0x00, 0x00, 0x00}

/* ============================================================================
 * BMS 状态枚举
 * ============================================================================
 */

/**
 * enum bms_charge_status - 电池充放电状态
 * @BMS_STATUS_IDLE:        静置，无电流
 * @BMS_STATUS_CHARGING:    充电中（电流为负）
 * @BMS_STATUS_DISCHARGING: 放电中（电流为正）
 */
enum bms_charge_status {
	BMS_STATUS_IDLE		= 0,
	BMS_STATUS_CHARGING	= 1,
	BMS_STATUS_DISCHARGING	= 2,
};

/**
 * enum bms_sys_status - 系统允许的工作模式
 * @BMS_SYS_CHARGE_ONLY:        只允许充电
 * @BMS_SYS_DISCHARGE_ONLY:     只允许放电
 * @BMS_SYS_CHARGE_DISCHARGE:   允许充放电
 * @BMS_SYS_DISABLE:            禁止充放电
 */
enum bms_sys_status {
	BMS_SYS_CHARGE_ONLY		= 1,
	BMS_SYS_DISCHARGE_ONLY		= 2,
	BMS_SYS_CHARGE_DISCHARGE	= 3,
	BMS_SYS_DISABLE			= 4,
};

/* ============================================================================
 * 故障位定义（协议中的故障列表 1～5）
 * ============================================================================
 */

/* 故障列表1：总压 / 单体电压报警 */
#define BMS_FAULT1_TOTAL_VOLT_HIGH_L1   0x80
#define BMS_FAULT1_TOTAL_VOLT_HIGH_L2   0x40
#define BMS_FAULT1_TOTAL_VOLT_LOW_L1    0x20
#define BMS_FAULT1_TOTAL_VOLT_LOW_L2    0x10
#define BMS_FAULT1_CELL_VOLT_HIGH_L1    0x08
#define BMS_FAULT1_CELL_VOLT_HIGH_L2    0x04
#define BMS_FAULT1_CELL_VOLT_LOW_L1     0x02
#define BMS_FAULT1_CELL_VOLT_LOW_L2     0x01

/* 故障列表2：过流 / 温度报警 */
#define BMS_FAULT2_DIS_OC_L1            0x80
#define BMS_FAULT2_DIS_OC_L2            0x40
#define BMS_FAULT2_CHG_OC_L1            0x20
#define BMS_FAULT2_CHG_OC_L2            0x10
#define BMS_FAULT2_TEMP_HIGH_L1         0x08
#define BMS_FAULT2_TEMP_HIGH_L2         0x04
#define BMS_FAULT2_TEMP_LOW_L1          0x02
#define BMS_FAULT2_TEMP_LOW_L2          0x01

/* 故障列表3：SOC过低 / 压差过大报警 */
#define BMS_FAULT3_SOC_LOW_L1           0x80
#define BMS_FAULT3_SOC_LOW_L2           0x40
#define BMS_FAULT3_DELTA_VOLT_HIGH_L1   0x20
#define BMS_FAULT3_DELTA_VOLT_HIGH_L2   0x10

/* 故障列表4：放电/充电温度超出范围报警 */
#define BMS_FAULT4_DIS_TEMP_LOW_L1      0x80
#define BMS_FAULT4_DIS_TEMP_LOW_L2      0x40
#define BMS_FAULT4_DIS_TEMP_HIGH_L1     0x20
#define BMS_FAULT4_DIS_TEMP_HIGH_L2     0x10
#define BMS_FAULT4_CHG_TEMP_LOW_L1      0x08
#define BMS_FAULT4_CHG_TEMP_LOW_L2      0x04
#define BMS_FAULT4_CHG_TEMP_HIGH_L1     0x02
#define BMS_FAULT4_CHG_TEMP_HIGH_L2     0x01

/* 故障列表5：短路报警 */
#define BMS_FAULT5_SHORT_CIRCUIT_L1     0x20
#define BMS_FAULT5_SHORT_CIRCUIT_L2     0x10

/* 故障列表6：绝缘故障（协议中提及但未在数据帧中传输） */
#define BMS_FAULT6_INSULATION_L1        0x20
#define BMS_FAULT6_INSULATION_L2        0x10

/* ============================================================================
 * 主数据结构：BMS 全部信息
 * ============================================================================
 */


/**
 * struct bms_info_phy - 聚合所有 7 个响应帧的 BMS 数据
 *
 * 成功调用 bms_request_info() 后，本结构体将协议对应的struct bms_info_protocol转换为
 * 物理电池参数、状态和故障标志的结构变量struct bms_info_phy。
 *
 * 多字节数值按主机字节序存储（CAN 负载为小端，已转换）。
 * 温度存储值为 int8_t，实际温度(℃) = 存储值 - 40。
 */
struct bms_info_phy {
	/* ---------- 帧 1 (0x180060F4) ---------- */
	float total_voltage;	/* 总电压，0.1V （如 4200 → 420.0V） */
	float  current;		/* 电流，0.1A，正=放电，负=充电 */
	uint8_t  soc;			/* 荷电状态，0～100% */
	uint16_t insulation_res;	/* 绝缘电阻，1kΩ */
	uint8_t  soh;			/* 健康状态，0～100% */

	/* ---------- 帧 2 (0x180160F4) ---------- */
	uint16_t max_cell_voltage;	/* 最大单体电压，1mV */
	uint8_t  max_cell_pos;		/* 最大电压所在位置（电芯编号） */
	uint16_t min_cell_voltage;	/* 最小单体电压，1mV */
	uint8_t  min_cell_pos;		/* 最小电压所在位置 */
	uint16_t delta_voltage;		/* 压差（最大-最小），1mV */

	/* ---------- 帧 3 (0x180260F4) ---------- */
	int8_t   max_temperature;	/* 最大温度存储值，实际 = 存储值 - 40 (℃) */
	uint8_t  max_temp_pos;		/* 最大温度传感器位置 */
	int8_t   min_temperature;	/* 最小温度存储值，实际 = 存储值 - 40 (℃) */
	uint8_t  min_temp_pos;		/* 最小温度传感器位置 */
	uint8_t  delta_temperature;	/* 温差，1℃（无偏移） */

	/* ---------- 帧 4 (0x180360F4) ---------- */
	uint8_t  fault1;		/* 故障列表1（总压/单体电压） */
	uint8_t  fault2;		/* 故障列表2（过流/温度） */
	uint8_t  fault3;		/* 故障列表3（低SOC/高压差） */
	uint8_t  fault4;		/* 故障列表4（充放电温度范围） */
	uint8_t  fault5;		/* 故障列表5（短路） */
	uint16_t cycle_count;		/* 循环次数 */

	/* ---------- 帧 5 (0x180460F4) 需要确认 --------------------------------------------- */
	float max_charge_current;	/* 最大允许充电电流，0.1A（正值） */
	float max_discharge_current;	/* 最大允许放电电流，0.1A（正值） */
	float max_charge_voltage;	/* 最大允许充电电压，0.1V */
	float min_discharge_voltage;	/* 最小允许放电电压，0.1V */

	/* ---------- 帧 6 (0x180560F4) ---------- */
	float accum_charge_cap;	/* 累计充电电量，0.1kWh */
	float accum_discharge_cap;	/* 累计放电电量，0.1kWh */

	/* ---------- 帧 7 (0x180660F4) ---------- */
	uint8_t  charge_status;		/* 充放电状态，见 enum bms_charge_status */
	uint8_t  sys_status;		/* 系统状态，见 enum bms_sys_status */
	uint8_t  mosfet_status;		/* MOSFET状态：bit0=驱动1，bit1=驱动2，1=闭合，0=断开 */
};

/* ============================================================================
 * API 函数声明
 * ============================================================================
 */

/**
 * bms_request_info() - 请求所有 BMS 信息并填充结构体
 * @sock:       CAN 套接字描述符
 * @info:       指向 bms_info_phy 结构体的指针，用于接收数据
 * @timeout_ms: 每个响应帧的超时时间（毫秒）
 *
 * 依次发送七个请求帧（0x1800F460 … 0x1806F460），等待对应的响应帧，
 * 解析后存入 info 结构体。若某个响应超时，则重试最多 BMS_MAX_RETRIES 次。
 *
 * 返回：成功返回 0（七个帧均成功接收并解析），失败返回 -1。
 */
int bms_request_info(int sock, struct bms_info_phy *info, int timeout_ms);

/**
 * bms_print_info() - 打印 BMS 所有信息至标准输出（调试用）
 * @info: 指向已填充的 bms_info 结构体
 *
 * 以人类可读的格式显示所有电池参数、状态标志和故障寄存器。
 * 温度值会自动从存储值转换为实际摄氏度。
 */
void bms_print_info(const struct bms_info_phy *info);

#endif /* _BMS_PROTOCOL_H */
