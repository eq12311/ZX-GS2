#!/usr/bin/env bash
# 挂纱2号（ZX-GS2）工控机开机自启脚本
# 1) 加载 ROS 与工作空间环境；2) 若 ROS master 未运行则先拉起 roscore；
# 3) 运行唯一主程序 robot.py（已改为只加载 ActionSingle.py；启动后 robotInit 会自动 GrpEnable 使能并回零）。
set -u

source /home/jyagv/jyznrobot_ws/devel/setup.bash
export PYTHONUNBUFFERED=1

if ! rosnode list >/dev/null 2>&1; then
  echo "[autostart] ROS master 未运行，启动 roscore ..."
  roscore >/tmp/roscore_guasharobot.log 2>&1 &
  for _ in $(seq 1 30); do
    rosnode list >/dev/null 2>&1 && break
    sleep 1
  done
fi

cd /home/jyagv/jyznrobot_ws/src/amr_robot/src || exit 1
exec rosrun amr_robot src/robot.py
