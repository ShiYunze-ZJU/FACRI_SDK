#!/bin/bash
# setup_can.sh - CAN接口配置脚本-By-ZhiAnXun

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# 显示标题
echo -e "${GREEN}=== CAN接口配置工具 ===${NC}"
echo ""

# 检查权限
if [ "$EUID" -ne 0 ]; then 
    echo -e "${RED}请使用sudo运行此脚本${NC}"
    exit 1
fi

# 检查参数
if [ $# -eq 0 ]; then
    echo "使用方法: $0 [选项]"
    echo "选项:"
    echo "  setup-vcan    创建虚拟CAN接口"
    echo "  setup-can0    配置真实CAN接口 (1Mbps)"
    echo "  setup-can0-bitrate <bitrate> 配置真实CAN接口指定比特率"
    echo "  list          列出所有CAN接口"
    echo "  status        查看CAN接口状态"
    echo "  remove-all    移除所有虚拟CAN接口"
    exit 1
fi

case $1 in
    setup-vcan)
        echo -e "${YELLOW}正在创建虚拟CAN接口 vcan0...${NC}"
        modprobe can
        modprobe can_raw
        modprobe vcan
        
        # 检查是否已存在
        if ip link show vcan0 2>/dev/null; then
            echo -e "${YELLOW}vcan0 已存在，重新配置...${NC}"
            ip link set dev vcan0 down
            ip link delete vcan0
        fi
        
        # 创建虚拟CAN接口
        ip link add dev vcan0 type vcan
        ip link set up vcan0
        
        # 验证
        if ip link show vcan0 | grep -q "state UP"; then
            echo -e "${GREEN}虚拟CAN接口 vcan0 创建成功${NC}"
            echo "接口状态:"
            ip -details link show vcan0
        else
            echo -e "${RED}创建虚拟CAN接口失败${NC}"
        fi
        ;;
    
    setup-can0)
        BITRATE=1000000
        echo -e "${YELLOW}正在配置CAN接口 can0 (比特率: $BITRATE)...${NC}"
        
        modprobe can
        modprobe can_raw
        
        # 检查接口是否存在
        if ! ip link show can0 2>/dev/null; then
            echo -e "${RED}接口 can0 不存在${NC}"
            echo "请确保CAN硬件已连接"
            exit 1
        fi
        
        # 配置接口
        ip link set can0 down
        ip link set can0 up type can bitrate $BITRATE
        
        # 验证
        if ip link show can0 | grep -q "state UP"; then
            echo -e "${GREEN}CAN接口 can0 配置成功${NC}"
            echo "接口状态:"
            ip -details link show can0
        else
            echo -e "${RED}配置CAN接口失败${NC}"
        fi
        ;;
    
    setup-can0-bitrate)
        if [ -z "$2" ]; then
            echo -e "${RED}请指定比特率${NC}"
            echo "例如: $0 setup-can0-bitrate 500000"
            exit 1
        fi
        
        BITRATE=$2
        echo -e "${YELLOW}正在配置CAN接口 can0 (比特率: $BITRATE)...${NC}"
        
        modprobe can
        modprobe can_raw
        
        # 检查接口是否存在
        if ! ip link show can0 2>/dev/null; then
            echo -e "${RED}接口 can0 不存在${NC}"
            echo "请确保CAN硬件已连接"
            exit 1
        fi
        
        # 配置接口
        ip link set can0 down
        ip link set can0 up type can bitrate $BITRATE
        
        # 验证
        if ip link show can0 | grep -q "state UP"; then
            echo -e "${GREEN}CAN接口 can0 配置成功${NC}"
            echo "接口状态:"
            ip -details link show can0
        else
            echo -e "${RED}配置CAN接口失败${NC}"
        fi
        ;;
    
    list)
        echo -e "${YELLOW}可用的CAN接口:${NC}"
        ip link show | grep -E "can[0-9]+|vcan[0-9]+" | awk -F: '{print $2}'
        
        echo -e "\n${YELLOW}已加载的内核模块:${NC}"
        lsmod | grep -E "^can|^vcan"
        ;;
    
    status)
        echo -e "${YELLOW}CAN接口状态:${NC}"
        for iface in $(ip link show | grep -E "can[0-9]+|vcan[0-9]+" | awk -F: '{print $2}' | tr -d ' '); do
            echo "=== 接口: $iface ==="
            ip -details -statistics link show $iface
            echo ""
        done
        
        echo -e "${YELLOW}CAN总线统计:${NC}"
        if [ -f /proc/net/can/stats ]; then
            cat /proc/net/can/stats
        else
            echo "无法读取CAN统计信息"
        fi
        ;;
    
    remove-all)
        echo -e "${YELLOW}正在移除所有虚拟CAN接口...${NC}"
        
        # 获取所有虚拟CAN接口
        VCAN_IFACES=$(ip link show | grep "vcan[0-9]\+" | awk -F: '{print $2}' | tr -d ' ')
        
        if [ -z "$VCAN_IFACES" ]; then
            echo "未找到虚拟CAN接口"
        else
            for iface in $VCAN_IFACES; do
                echo "移除接口: $iface"
                ip link set dev $iface down
                ip link delete $iface
            done
            echo -e "${GREEN}所有虚拟CAN接口已移除${NC}"
        fi
        ;;
    
    *)
        echo -e "${RED}未知选项: $1${NC}"
        echo "使用 'help' 查看可用选项"
        ;;
esac
