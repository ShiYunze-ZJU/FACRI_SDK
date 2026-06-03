#include "LOG/log.hpp"

// 定义日志级别的枚举变量，用于控制EHA和EMA协议控制can时的日志级别
CanDebugLevel current_can_debug_level = DEBUG_LEVEL_INFO;

// 改变日志的当前级别
void set_can_debug_level(CanDebugLevel  level)
{
	current_can_debug_level = level;
}

