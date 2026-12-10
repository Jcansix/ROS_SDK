# 独立倒车专项测试

保留底盘、相机和 `em_line_sensor_node`；停止整个 `mission.launch.py` 任务，避免与 `/cmd_vel` 冲突。`/distance/stop` 只停车，不退出速度发布者，因此不能代替退出任务进程。

车尾增益保持开启。脚本从任务包的 `config/rear_line_calibration.yaml` 读取零点，目前为 21。车头模块检测到线时，以倒车起点的前后误差为基线；两个模块安装方向相差 180°，按物理方向归一等价于对原始误差求平均和差分：平均部分修正车体中心线横向位置，差分部分修正航向，并叠加低通后的底盘实际角速度阻尼。车头丢线时自动退回仅车尾控制。默认不运动，明确添加 `--run` 才开始倒车。

```bash
source ~/wheeltec_ros2/install/setup.bash
# 只读检查 10 秒，无速度发布者
python3 ~/wheeltec_ros2/tools/reverse_line_test.py
# 低速首轮：先将车身沿线摆正，车尾中间探头对线
python3 ~/wheeltec_ros2/tools/reverse_line_test.py --run --speed 0.05 --distance 0.5
# 首轮正常后可扩大距离；不要求每次均运行
python3 ~/wheeltec_ros2/tools/reverse_line_test.py --run --speed 0.05 --distance 1.0
# 实车若辅助修正过强或过弱，可在 0.0001～0.01 内调整；默认 0.003
python3 ~/wheeltec_ros2/tools/reverse_line_test.py \
  --run --speed 0.1 --distance 0.5 \
  --center-gain 0.0020 \
  --front-heading-gain 0.0030 \
  --front-heading-min-scale 0.75 \
  --yaw-damping 0.25 \
  --turn-activation-error 5 \
  --min-turn-radps 0.04
```

最大允许速度 0.2 m/s，距离 0.1～8 m。最后 10 cm 减速，距离由里程计计算。保持车头原方向倒车，车尾模块为旋转 180° 安装。车尾模块负责主循线和速度，车头模块检测到线时用于航向跑偏辅助；车头丢线后仅保留车尾控制。Tag 不参与此脚本。

双模块都可用时，车尾主转向由双模块控制替代；车头丢线后恢复原来的车尾 -0.003 误差控制。默认中心线增益 0.002、航向增益 0.003、角速度阻尼 0.25、角速度低通 0.1 s。中心或航向误差达到 5 个单位时，双模块转向至少输出 0.04 rad/s，以补偿底盘对低角速度的机械死区；低于阈值时仍按比例控制。低速时双模块控制至少保持 0.75 的比例，转向上限 0.15 rad/s，角速度变化率限制 0.3 rad/s²。不自动改零点、不修改里程计坐标、不尝试丢线找回。

启动前检查车辆停稳、车尾在线、传感器新鲜、无其他速度发布者。丢线、数据过期、里程计跳变、发布者冲突、超时或 Ctrl+C 时停车。突然断电/进程被强杀仍依赖底盘命令超时机制。

日志：`~/wheeltec_ros2/log/reverse_tests/<每次独立目录>/`：

- `samples.csv`：约 20 Hz，前后模块检测标记、原始三路/总和/位置/误差，后模块补偿后误差，中心线偏移、航向偏移、位置与航向控制量、低通角速度、阻尼量、里程计和最终指令。
- `summary.json`：停止原因、最终里程、中心/航向/阻尼参数、配置和退出时是否确认静止。

文件名使用小车系统时间，该时钟可能不正确；CSV 使用本次运行经过时间。只读模式指令列留空，未收到必要传感器数据时样本文件只有表头。
