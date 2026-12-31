# 大圆机挂纱动作程序（ZX-GS）

大圆机自动挂纱机械臂控制代码与挂纱动作调整记录。

## 目录说明

- `extracted/`：当前程序源码与标定/参数文件（`ActionSingle.py`（现场唯一动作程序）、`ScaraDriver.py`、`upperConnectVisual.py`、`robot.py`、`serialdemo.py`、`SetLink.py`、`calculation.py`、`Tmodule.py`、`params.yaml` 等）。`*.orig` 为修改前原始备份（`git apply` 补丁基线）。`ActionSingle_fan.py` 自 2026-12-29 起仅作历史对照保留，不再被 `robot.py` 导入、不参与运行与部署。
  - `extracted/history/`：原包里的历史版本/对照副本（`ActionSingle (14g).py`、`ActionSingle12.10.py`、`robot2.py` 等 15 个），仅供回溯，不参与当前运行。
- `deploy/`：已同步、可直接拷到机器人现场覆盖的部署文件（目录内现在只保留 6 个 `.py`）。
  - `ActionSingle.py`（现场唯一动作程序；`robot.py` 只导入并实例化它的 `SingleAction`，2026-12-29 起不再使用 `ActionSingle_fan.py`）
  - `upperConnectVisual.py`（视觉通信超时撞车修复版）
  - `ScaraDriver.py`（含逆解/控制器报警保护）
  - `upperConnectROS.py`、`robot.py`（故障状态上报 RCS、锁定 Error 禁止小车前进；robot.py 仅加载 ActionSingle.py）
  - `autostart/`：工控机开机自启模板 `guasharobot.service`（systemd）与 `start_guasharobot.sh`（加载 ROS 环境、无 master 时拉起 roscore、运行唯一 robot.py）；安装方法见说明第 61 节
- `vision/`：挂纱视觉节点程序源码（解压自现场 `src.zip`，含 `VisulGS.py`、`UpperHook*.py`、`HookGeometry.py`、`HookFailureCapture.py` 等当前源码；历史版本 zip、`.vscode` 已移出仓库，`logs/` 日志与 `__pycache__` 未入库。注意 `vision/upperConnectVisual.py` 为压缩包内附带副本，机器人通信模块请用 `deploy/upperConnectVisual.py`）。
- `挂纱动作说明.md`：挂纱动作原理与历次现场问题调整记录（第 0~59 节），调动作前先看对应章节。
- `test_ik_fault.py`：离线桩测试脚本（不连真机，验证逆解保护、过渡点倾转、插入深度、退钩下探、钩号偏移等）。
- `*.patch`：相对原始版本（`*.orig`）的累积/阶段补丁，`git apply` 可用。`挂纱动作说明.patch` 与 `逆解保护与上挂钩过渡点.patch` 为同一份最新累积补丁（前者偏记录名、后者偏功能名，可按需 `git apply`）；`挂钩插入深度.patch` 为历史阶段补丁。

## 本地归档（不随 Git 上传）

现场日志、失败图片包、原 `src.zip` 与整理出的历史 zip/IDE 配置已移到仓库外：`D:\DSHWJ\dyj_gs_archive\`

| 归档子目录 | 内容 |
|---|---|
| `deploy_runtime/` | `2026-12-23.log`、`2026-12-24.log`、`vis.log`、`12.23.zip`、`hook_failures.zip`、`src.zip` |
| `root_logs/` | `log_60.txt`、`log_60_condensed.txt` |
| `vision_history_zips/` | 13 个挂纱视觉历史版本 zip |
| `ide_meta/` | 原 `vision/.vscode` |

需要查现场日志或历史视觉版本时到上述目录取用；Git 历史中仍保留这些文件被移出前的提交。

## 当前部署基线（2026-12-30）

| 文件 | SHA256 前 16 位 | 说明 |
|---|---|---|
| `ActionSingle.py` | `42842ec769f23e72` | 下钩 bias −40；上钩退钩低位后退；逆解/报警 MotionFault 保护；robotInit 记录故障；取消可中断回零；13处等到位+20018瞬态重试；PLACE_FIXED 按现场表；下排优先顺序；取纱看纱动作轨迹恢复原版；**2026-12-29 重新标定：6 组 CALIB_SETS 的 camera_T/rotation 更新（1229.zip）**；**夹爪串口连续失败→MotionFault(20032) 停机（serialdemo comm_fault）**；**现场实际加载（2026-12-29 起 robot.py 只导入并实例化本文件）**；**2026-12-29 18:00 现场改坐标：8 处 clamp_T2 的 Y 0.5084193→10.5084193（+10mm，X/Z 不变）**；**2026-12-30 开机自动使能：error=0/errcode=0/enable=0 时自动 GrpEnable 并回读 enable=1 后清除锁存继续回零**；**2026-12-30 上钩过渡点沿挂钩方向内移 2cm（远离大圆机内圈，下钩/挂点/深度不变）**；**2026-12-30 26~31特殊组完全跳过腕部切换（不重算、不拦截、沿用控制器原解；ActionSingle 同步当前钩号给 ScaraDriver）**；**2026-12-31 robotInit 自动使能日志增 electrify**；**2026-12-31 取纱锭托盘第2次全局识别位再往托盘中间移 2cm：Y 581→601（[0,601,730]）**；**2026-12-31 26~31下挂钩抬升后高位点世界X−2cm（-403.397→-423.397，初版4cm太多改2cm）**；**2026-12-31 修复 26~31 腕部跳过未生效（executionStep 用实例属性 active_use_hook/active_hook_idx 而非局部变量）**；**2026-12-31 26~31 上钩插入深度+15mm（180mm）**；**2026-12-31 26~31 下钩也叠加 +15mm（slanting bias -40→-25，挂点距 hook_long 170→185mm）**；**2026-12-31 现场新表：PLACE_FIXED 第 9 项 Y −579.16→−574.16（Y+5mm），其余 11 项不变**；**2026-12-31 QSD 从 AGV 托盘取纱固定高度降 5mm：get_point[2] 30→25（常量 QSD_AGV_PICK_Z=25.0）**；**2026-12-31 取纱锭两次全局识别高度都提高 1cm：第1次 [0,341,730]→[0,341,740]，第2次 [0,601,730]→[0,601,740]（CameraHeight=960 与下降过渡高度 550 不变）**；**2026-12-31 QSD 从 AGV 托盘取纱固定高度 30→25 降5mm 现场反馈太多，先后改 27（降3mm），最终定 28.0（QSD_AGV_PICK_Z=28.0，降 2mm）**；**2026-12-31 上纱下钩进太深：公共 HOOK_INSERT_BIAS[slanting] −40→−50（下钩最终挂点沿钩轴再往外退 1cm；26~31 下钩 −25→−35，普通下钩 −40→−50；上钩不变）**；**2026-12-31 AGV 托盘取纱高度按排区分：边缘两排（第1、4排）保持 28.0 不变，中间两排（第2、3排）抬高 5mm→33.0（常量 `QSD_TRAY_MID_Z_RAISE=5.0`，按全局扫描拟合的 4 排中心判定）**；**2026-12-31 紧急修复：新增两行日志误混用 `%.1f/%d` 与 `.format({})` 抛 `Unknown format code 'f'` 异常，被 robot.py 兜底捕获上报 code=-1 锁定 Error（机械臂无故障）；已改纯 `{}` 格式化并补端到端测试 X22**；**2026-12-31 19:20 第4排（上边缘排）再高 5mm：第1排 28.0、第2/3排 33.0 不变，第4排 38.0（新增 `QSD_TRAY_ROW4_Z_RAISE=5.0`），并改为先按 Y 间隙聚簇再判排防止同排散差点被拆散** |
| `ScaraDriver.py` | `eee032373464c2e2` | 报警10017/20018识别；J5<0 腕部翻转拦截（26~31 特殊组完全跳过腕部切换）；**GrpEnable 等伺服上电 electrify=1 后使能、20018 持续重试最长60s**；readRobotStateEx 解析 electrify 等；轮询日志限流；WayPoint2 20018 等到位瞬态重试 |
| `serialdemo.py` | `2b404b17bf038360` | 夹爪串口通信保护：连续3次事务失败自动 close+按VID/PID重开 FT232R 串口（清 EPIPE stall），达上限锁存 comm_fault(code=20032) 由 ActionSingle 上报 MotionFault；serialdemo 进程内单例（两个 SingleAction 共用同一句柄）；夹爪使能 k1/k2 清缓冲+单发+精确读8字节校验 |
| `upperConnectROS.py` | `52ddc7064bb935df` | 新增 report_fault：失败时 ret_code=故障码、arm_status=2、act_status=2(未完成)、锁定 Error、发布 /robot_alarm |
| `robot.py` | `5d94ef097fa527ff` | 2026-12-29 起只 `from ActionSingle import *` 并只实例化一个 `SingleAction`，不再导入/实例化 `ActionSingle_fan.py`/`SingleAction2`；platform_Yarn/Yarn_platform 返回 False 时 _abort_on_fault 上报故障并终止业务线程，不再上报完成/不清故障 |
| `upperConnectVisual.py` | `ae8e08a1d85966d7` | 视觉通信接收超时 10s→12.5s、去掉超时后额外 1s sleep；握手失败日志限流 |

> 2026-12-29 起现场只运行 `ActionSingle.py`；`extracted/ActionSingle_fan.py` 仅历史对照保留（不再导入、不部署），`deploy/` 现为 6 个 `.py`。

## 离线测试

```bash
python test_ik_fault.py
```

## 现场部署路径

机器人端目录：`/home/jyagv/jyznrobot_ws/src/amr_robot/src/`（替换文件后重启 Python 主程序）。
