
更新日期: 2025年12月19日

1. 概述

	本工程为机器人关节涉及到的5种电机提供基于电机控制协议的控制接口，支持的5种电机如下:

	1) EHA(自研)
	2) EMA(自研)
	3) 钛虎(CRA-RI60-70-PRO)
	4) 达妙(DM-4310-2EC-48V)
	5) 新剑(3900N-48V)

2. Linux SocketCAN 电机控制系统

	基于标准Linux SocketCAN接口的电机控制系统，用于控制和监控CAN总线上的电机设备。

2.1 功能

	使用标准Linux SocketCAN通讯方式收发CAN帧
	支持位置、速度、电流控制

2.2 系统要求

	Ubuntu 22.04 LTS
	Linux内核 4.14+ (支持SocketCAN)
	G++编译器、cmake、make等工具

2.3 快速开始

	1) 安装依赖

	# sudo apt update
	# sudo apt install build-essential can-utils

	2) 工程测试程序的编译

	# cd scripts
	# ./compile.sh

	3) 执行
	# cd build/bin/
	# sudo ./RoboJoint_can_test

3. 工程介绍

3.1 文件目录树

	├── build
	├── CMakeLists.txt
	├── doc
	├── include
	│   ├── DAMIAO
	│   │   ├── DAMIAO_HW.hpp
	│   │   ├── DAMIAO_protocol.hpp
	│   │   ├── DAMIAO_socketcan.hpp
	│   │   └── types.hpp
	│   ├── DAMIAO_control_loop.hpp
	│   ├── EHA
	│   │   └── EHA_protocol.hpp
	│   ├── EHA_test.hpp
	│   ├── EMA
	│   │   └── EMA_protocol.hpp
	│   ├── EMA_test.hpp
	│   ├── LOG
	│   │   └── log.hpp
	│   ├── socketCAN
	│   │   ├── socketcanblk.hpp
	│   │   └── socketcanunblk.hpp
	│   ├── TAIHU
	│   │   ├── TAIHU_control.hpp
	│   │   └── TAIHU_protocol.hpp
	│   ├── TAIHU_test.hpp
	│   └── XINJIAN
	│       └── XINJIAN_protocol.hpp
	├── readme.txt
	├── scripts
	│   ├── compile.sh
	│   └── setup_can.sh
	└── src
	    ├── DAMIAO
	    │   ├── DAMIAO_HW.cpp
	    │   ├── DAMIAO_protocol.cpp
	    │   └── DAMIAO_socketcan.cpp
	    ├── DAMIAO_control_loop.cpp
	    ├── EHA
	    │   └── EHA_protocol.cpp
	    ├── EHA_test.cpp
	    ├── EMA
	    │   └── EMA_protocol.cpp
	    ├── EMA_test.cpp
	    ├── LOG
	    │   └── log.cpp
	    ├── main.cpp
	    ├── socketCAN
	    │   ├── socketcanblk.cpp
	    │   └── socketcanunblk.cpp
	    ├── TAIHU_test.cpp
	    └── XINJIAN
	        └── XINJIAN_protocol.cpp

3.2 工程的编译管理介绍

	cmake 工具管理工具对应的工程管理文件
	CMakeLists.txt

3.3 Linux 系统创建标准socketCan通讯接口

	1) 创建阻塞型通讯的socketCAN文件描述符接口实现及头文件

	├── socketCAN
	│   ├── socketcanblk.hpp
	│   └── socketcanunblk.hpp
	├── socketCAN
	│   ├── socketcanblk.cpp
	│   └── socketcanunblk.cpp

	钛虎的电机通讯使用阻塞型通讯，对钛虎电机发送控制帧或接受反馈帧
	前，请先行调用此头文件中的接口创建通讯所需的socketCAN文件描述符。调用
	此接口前请确认对应的电机挂在哪个can总线上，比如can0还是can1还是canx。
	一个can总线对应一个socketCAN文件描述符即可。

	“	
	比如，can2上挂了7个钛虎电机这7个电机通过电机的ID区分，
	socketCAN文件描述符仅需创建一个与can2对应的文件描述符即可。即调用接口
	int socketcan_fd;
	can_init_for_blk_socketcan(&socketcan_fd, "can2", 1000000);
	钛虎电机发送或接收反馈帧对应的接口需要的文件描述符传递此即可。
	”

	2) 创建非阻塞型通讯的socketCAN文件描述符

	├── socketCAN
	│   └── socketcanunblk.hpp
	├── socketCAN
	│   └── socketcanunblk.cpp

	EHA、EMA、XINJIAN(新剑)三种电机通讯使用非阻塞型通讯，对这两种的
	电机发送控制帧或接收反馈帧前，请先调用此头文件中的接口创建通讯所需的
	socketCAN文件描述符。调用此接口前请确认对应的电机挂在哪个can总线上，比
	如can0还是can1还是canx。一个can总线对应一个socketCAN文件描述符即可。

	“	
	比如，can5上挂了3个EHA电机和5个EMA电机, can5上的8个电机通过ID区
	分，socketCAN文件描述符仅需创建一个与can5对应的文件描述符即可。即调用接口
	int socketcan_fd;
	can_init_for_unblk_socketcan(&socketcan_fd, "can5", 1000000);
	钛虎电机发送或接收反馈帧对应的接口需要的文件描述符传递此即可。
	”

3.4 EHA 电机相关接口

	├── EHA
	│   └── EHA_protocol.cpp
	├── EHA
	    └── EHA_protocol.hpp

	EHA 电机的控制及状态获取基于socketcan的非阻塞型通讯，依据对应EHA型号电机
	的协议手册实现了电机控制相关的接口及数据类型。

3.5 EMA 电机相关接口

	├── EMA
	│   └── EMA_protocol.cpp
	├── EMA
	    └── EMA_protocol.hpp

	EMA 电机的控制及状态获取基于socketcan的非阻塞型通讯，依据对应EMA型号电机
	的协议手册实现了电机控制相关的接口及数据类型。

3.6 钛虎 电机相关接口

	 TAIHU
	 ├── TAIHU_control.hpp
	 └── TAIHU_protocol.hpp

	TAIHU(钛虎) 电机的控制及状态获取基于socketcan的阻塞型通讯，依据对应
	TAIHU(钛虎)电机型号的协议手册实现了电机控制相关的接口及数据类型。

3.7 新剑 电机接口

	XINJIAN
	├── XINJIAN_protocol.hpp
	XINJIAN
	└── XINJIAN_protocol.cpp
	
	XINJIAN(新剑)电机的控制及状态获取基于socketcan的非阻塞型通讯，依据对应
	XINJIAN(新剑)电机型号的协议手册实现了电机控制相关的接口及数据类型。

3.8 达妙 电机接口

	├── DAMIAO
	    ├── DAMIAO_HW.hpp
	    ├── DAMIAO_protocol.hpp
	    ├── DAMIAO_socketcan.hpp
	    └── types.hpp
    	├── DAMIAO
    	    ├── DAMIAO_HW.cpp
    	    ├── DAMIAO_protocol.cpp
    	    └── DAMIAO_socketcan.cpp

	DAMIAO(达妙)电机的控制及状态获取基于socketcan的阻塞型通讯，依据对应
	DAMIAO(达妙)电机型号的协议手册实现了电机控制相关的接口及数据类型。

	备注：此电机驱动基于达妙源码修改调试。

3.9 日志

	├── LOG
	│    └── log.cpp
	├── LOG
	     └── log.hpp

	开发过程中根据需要可调用对应级别的日志打印接口。

3.10 测试程序的封装接口

	1) main主程序介绍

		main.cpp 中包含了5种电机的测试核心接口调用，根据要测试的电机种类可以修改TEST_TYPE的值，TEST_TYPE值的可为如下枚举常量之一。
	
		enum {
			TEST_EMA = 1,            // EMA测试case
			TEST_EHA = 2,            // EHA测试case
			TEST_EHA_AND_EMA = 3,    // EHA和EMA多总线多电机测试case，2个总线上多个电机测试：can0上挂了一个EMA和一个EHA, can1上挂了一个EHA
			TEST_EMA_MULTIL = 4,     // 一个can总线多个EMA电机测试case，一个can0总线上挂两个ema电机测试
			TEST_TAIHU_MULTIL = 5,   // 钛虎测试case, 一个can0总线上挂多个TAIHU电机测试case
			TEST_XINJIAN = 6,		 // 新剑测试case，can0上挂一个新剑电机	
			TEST_DAMIAO = 7          // 达妙测试case，can0上挂一个达妙电机
		};
		
		// 当前测试哪种电机修改 TEST_TYPE 后面的值
		#define   TEST_TYPE   TEST_DAMIAO	

	1)EHA 电机测试接口封装

		├── EHA_test.cpp
		├── EHA_test.hpp

	2) EMA 电机测试接口封装

		├── EMA_test.cpp
		├── EMA_test.hpp

	3) TAIHU 电机测试接口封装

		├── TAIHU_test.cpp
		└── TAIHU_test.hpp

	4) 达妙 电机测试接口

		├── DAMIAO_control_loop.hpp
        	├── main.cpp
		├── DAMIAO_control_loop.cpp

	5) 新建 电机测试接口


4. 技术细节记录

4.1 EHA

	1). EHA的发送数据帧需要按照按位操作进行处理，定义为位域有问题。
	2). EHA的反馈帧解析按照位域定义会有问题，按照位操作进行可解决问题。

	注: 此C++代码依据协议编写。
4.2 EMA
	1).EMA传输的帧为扩展帧 

	传输的帧的can_id需要在标准帧标识符的基础上按位或 (1 << 31)。比如：

	struct can_frame 	send_frame;
	send_frame.can_id = 0x7FF | (1 << 31);  //标准帧标识符为0x7FF


	2). 标识符

	EMA协议文档中关于组合标识符类似2F + ID，写程序时按照如下
	方式组合标准帧标识符

	(0x2f << 8) | ID 

	因为EMA传输的帧为扩展帧，所以帧结构中can_id按照如下设置：

	(0x2f << 8) | ID | (1 << 31)

	注: 此C++代码依据协议编写。

4.3 TAIHU(钛虎电机)

	支持SDO和PDO

	1). PDO映射

	电机掉电PDO映射不会保存，每次开机需要对TAIHU(钛虎电机)的每个
	电机进行PDO映射。

	注: 此C++代码从ROS中抽取修改调试验证。

4.4 XINJIAN(新剑电机)
	
	支持SDO和PDO

	新剑电机的PDO1映射出场已固定，对于开发者来讲直接操作即可。

	注: C++代码参考了厂商的python编写。

4.5 DAMIAO(达妙电机)

	注: C++代码复用了gitee达妙的代码，依据实际硬件修改调试。


```
sudo ip link set can0 up type can bitrate 1000000
sudo ip link set can0 up
ip --details link
```


CAN FD设备需要运行另外一条命令，设置波特率和数据速率
```
sudo ip link set can0 up type can bitrate 1000000 dbitrate 5000000 fd on

或者 sudo ip link set can0 up type can bitrate 1000000 dbitrate 5000000 canfd on   (新版本的 SocketCAN )
sudo ip link set can0 up
ip --details link
```

## 钛虎电机的使用方法
1. 新买回来的电机，或者恢复到默认初始化的电机需要调用
```
pdo_remapp_for_nodeid(node_id)
```
这个函数，这个函数定义了`canopen`的PDO映射关系，一次执行会给电机写入很多配置参数，并存储在电机的NVM里，所以该功能只需要执行一次

2. 后续正常使用电机

```
th::MotorControl motor_control(fd);
motor_control.add_motor(can_id, 101.0);
motor_control.set_control_mode(can_id, th::MODE_CYCLIC_SYNC_POSITION);
motor_control.Enable_controlword(can_id);

```