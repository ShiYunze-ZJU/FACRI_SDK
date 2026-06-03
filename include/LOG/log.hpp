#ifndef EMA_EHA_LOG_HPP
#define EMA_EHA_LOG_HPP

#include <stdio.h>

//调试开关，修改这里的值用于控制调试信息
/* 
#define DEBUG_ENABLE 1

#if  DEBUG_ENABLE
#define DEBUG_PRINT(fmt, ...) printf("[DEBUG]" fmt, ##__VA_ARGS__)
#define DEBUG_PRINT_MSG(msg)  printf("[DEBUG] %s", msg)
#else
#define DEBUG_PRINT(fmt, ...)
#define DEBUG_PRINT_MSG(msg)
#endif 

*/

typedef enum {
	DEBUG_LEVEL_NONE = 0,
	DEBUG_LEVEL_ERROR = 1,
	DEBUG_LEVEL_WARNING = 2,
	DEBUG_LEVEL_INFO = 3,
	DEBUG_LEVEL_VERBOSE = 4
}CanDebugLevel;

extern CanDebugLevel current_can_debug_level;
extern void set_can_debug_level(CanDebugLevel  level);

#define LOG_ERROR(fmt, ...) \
	do {\
		if (current_can_debug_level >= DEBUG_LEVEL_ERROR) { \
			fprintf(stderr, "[ERROR][%s:%d] " fmt, __FILE__, __LINE__, ##__VA_ARGS__); \
		} \
	} while(0)		

#define LOG_WARNING(fmt, ...) \
	do {\
		if (current_can_debug_level >= DEBUG_LEVEL_WARNING) { \
			fprintf(stderr, "[WARNING][%s:%d] " fmt, __FILE__, __LINE__, ##__VA_ARGS__); \
		} \
	} while(0)

#define LOG_INFO(fmt, ...) \
	do {\
		if (current_can_debug_level >= DEBUG_LEVEL_INFO) { \
			fprintf(stderr, "[INFO][%s:%d] " fmt, __FILE__, __LINE__, ##__VA_ARGS__); \
		} \
	} while(0)
		
#define LOG_VERBOSE(fmt, ...) \
	do {\
		if (current_can_debug_level >= DEBUG_LEVEL_VERBOSE) { \
			fprintf(stderr, "[VERBOSE][%s:%d] " fmt, __FILE__, __LINE__, ##__VA_ARGS__); \
		} \
	} while(0)					
	
#endif
