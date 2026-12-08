#!/bin/bash
# 使用方法: ./debug_bt_top10.sh <ros2_node_name> [输出文件]

NODE_NAME="lv2_node"

if [[ -z "$NODE_NAME" ]]; then
  echo "Usage: $0 <ros2_node_name> [output_file]"
  exit 1
fi

# 找最新的 core dump PID
PID=$(coredumpctl list | grep "$NODE_NAME" | tail -1 | awk '{print $5}')
BINARY=$(coredumpctl list | grep "$NODE_NAME" | tail -1 | awk '{print $10}')

if [[ -z "$PID" ]]; then
  echo "No core dump found for $NODE_NAME"
  exit 1
fi

echo "Using core dump PID: $PID"

echo "Binary: $BINARY"

coredumpctl debug $PID << EOF
q
file $BINARY
y
bt 10
EOF

# sudo rm -rf /var/lib/systemd/coredump/*
# sudo journalctl --rotate
# sudo journalctl --vacuum-time=1s

# coredumpctl list
