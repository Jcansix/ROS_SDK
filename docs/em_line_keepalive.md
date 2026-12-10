# Tag 16 联动启动与电磁保活

本文用于从 Tag 16 启动逐站云台/雷达采集。电磁节点的断流重启已部署到小车；本地和小车上的 ROS 进程均由操作者启动。

## 先修复当前 Python 缓存错误

如果 `ros2` 报 `ValueError: bad marshal data (unknown type code)`，当前小车损坏的标准库缓存为 `/usr/lib/python3.10/logging/__pycache__/__init__.cpython-310.pyc`。保留损坏文件备份并让 Python 从配套源码重新生成：

```bash
sudo mv /usr/lib/python3.10/logging/__pycache__/__init__.cpython-310.pyc \
  /usr/lib/python3.10/logging/__pycache__/__init__.cpython-310.pyc.corrupt-backup
python3 -c 'import logging; print(logging.__file__)'
ros2 --help
```

只有 `ros2 --help` 正常显示帮助后，再继续启动。若目标 `.corrupt-backup` 已存在，先换一个备份后缀，不要覆盖备份。此步骤只移走 `.pyc` 缓存，不修改 Python 源码或 ROS 文件。

## 小车启动

先把车放到 **角反中心对准 Tag 16、摄像头看到 Tag 15** 的原起点，车头朝向 Tag 1，车身沿通电电磁线摆正。电磁数据发布恢复后仍需从 IDLE 开始任务。

检查是否有旧的传感器或 mission launch 正在运行，避免重复启动底盘、相机、任务或电磁串口节点：

```bash
pgrep -af 'teach_sensors.launch.py|mission.launch.py|em_line_sensor_node|distance_mission'
```

若有旧的 `mission.launch.py` 前台终端，先在该终端按 `Ctrl+C`。若后台任务仍存在，先查看其对应终端/日志并按既有流程停止，再继续。不要直接启动第二份相同节点。

### 1. 启动带电磁保活的传感器环境

在小车 SSH 终端执行。`nohup` 让 ROS launch 脱离 SSH shell；launch 会在电磁节点异常退出或连续 3 秒没有有效 EML2 帧时，于等待 2 秒后重新拉起节点。合法 `det=0` 帧不会触发重启。

```bash
cd ~/wheeltec_ros2
source /opt/ros/humble/setup.bash
source install/setup.bash
mkdir -p ~/wheeltec_ros2/log/background
nohup ros2 launch tag_distance_mission teach_sensors.launch.py \
  start_detector:=false \
  > ~/wheeltec_ros2/log/background/sensors_keepalive.log 2>&1 < /dev/null &
```

检查进程、发布者与数据频率：

```bash
sleep 3
pgrep -af 'teach_sensors.launch.py|em_line_sensor_node'
ros2 topic info /em_line_pair
timeout 4 ros2 topic hz /em_line_pair
tail -n 30 ~/wheeltec_ros2/log/background/sensors_keepalive.log
```

应看到 `/em_line_pair` 有且仅有 1 个 publisher，频率约 50 Hz。若不是这样，先停在这里查看 `sensors_keepalive.log`，不要启动任务。

### 2. 启动从 Tag 16 开始的任务

```bash
cd ~/wheeltec_ros2
source /opt/ros/humble/setup.bash
source install/setup.bash
nohup ros2 launch tag_distance_mission mission.launch.py \
  references_file:=/home/wheeltec/wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml \
  external_capture:=true \
  capture_start_tag:=16 \
  > ~/wheeltec_ros2/log/background/mission_tag16.log 2>&1 < /dev/null &
```

确认任务处于 `IDLE`，且已使用 `capture_start_tag:=16`：

```bash
sleep 4
ros2 topic echo /distance/status --once
tail -n 25 ~/wheeltec_ros2/log/background/mission_tag16.log
```

状态应为 `IDLE`、`expected_tag` 为 `16`、`capture_start_tag` 为 `16`。此时小车等待本地联动脚本，不要另调 `/distance/start`。

## Windows 启动逐站采集

在 Windows PowerShell 执行。脚本会提示输入小车 SSH 密码，不会把密码保存到命令行或文件：

```powershell
cd C:\Users\wang\Desktop\lujincan\hif_test_sdk
python .\station_capture_runner.py --run --password --start-tag 16
```

正常流程从 Tag 16 采集到 Tag 1；每站 13 个定义角（−60° 至 +60°，间隔 10°），每角度采集 10 秒。角度映射为定义角 = 云台回读角 − 90°，所以回读 30° 对应定义 −60°。运行前不要额外复位云台。

## SSH 断开后的行为

- 传感器 launch 由 `nohup` 脱离原 SSH shell。SSH 窗口关闭后，电磁 watchdog 仍运行。
- mission launch 同样由 `nohup` 启动。关闭用于启动它的 SSH 窗口不会结束 mission。
- Windows 联动脚本需要与小车保持网络连接；联动连接丢失时不要手动发车。重连前先检查小车 `/distance/status`。
- 传感器恢复数据只恢复发布，不会让已进入 `ERROR` 的任务自动继续。须检查状态与车辆位置，再按对应续采流程重新启动任务。
- 这些命令不会在系统重启后自动启动节点；整机断电/重启后要重复本节步骤。

日志位置：

```text
~/wheeltec_ros2/log/background/sensors_keepalive.log
~/wheeltec_ros2/log/background/mission_tag16.log
```

实时查看日志：

```bash
tail -f ~/wheeltec_ros2/log/background/sensors_keepalive.log
tail -f ~/wheeltec_ros2/log/background/mission_tag16.log
```

## 保活边界

传感器 launch 检测电磁节点退出、串口读取异常、串口打开失败以及连续 3 秒无有效双模块帧，并在 2 秒后重新启动电磁节点。它不自动复位任务、不发布伪造数据、不发底盘速度，也不处理整机掉电。任务原有传感器超时停车保护保持有效。

## 部署记录

保活源码已部署至 `/home/wheeltec/wheeltec_ros2` 并在小车上成功编译 `em_line_sensor` 与 `tag_distance_mission`。部署后的参数为 `data_timeout_sec=3.0`、`require_pair=true`；部署验收实测 `/em_line_pair` 单一 publisher、约 50 Hz。未执行人为断流测试。
