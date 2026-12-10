# 刷机后重新部署与采集操作（2026-10-24）

## 自动步进采集（当前推荐）

当前已保存目标 Tag16 的30帧参考（观测 Tag15）。停掉旧 `mission.launch.py` 或 `reflector_trial.launch.py`，只保留采集传感器环境，然后在车辆实际对准 Tag16 时运行：

```bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash
ros2 run tag_distance_mission distance_teach --auto-step --from-tag 16
```

- 已保存的首点不会再次自动采集或触发移动；输入 `n` 才前进至下一点。
- 每次新参考保存成功后等待2秒，沿电磁线前进，里程计目标为0.50m；停稳后等待人工精调。
- 人工校准后按回车采集下一点，成功保存后再自动前进。教学步进不加减视觉纵向偏差，正式任务仍保留原有补偿。
- `q` 退出；Ctrl+C 取消。行驶失败可能只走了一部分，禁止自动重走整段；人工移至并对准提示的下一站，输入 `c` 确认，再按回车采集。
- 最后目标Tag1保存后前进至Tag0并结束；不采Tag0参考。

完整新流程见源包 `TEACHING.md`。下方原有第3节命令未带 `--auto-step`，属于保留的全人工模式。

## 最新参数

用户重新确认：相机镜头中心到角反中心的前后水平距离为 37.5 cm，左右偏移为 0；停车平面误差限值为 6 cm。任务配置、采集器及小车上的角反参考文件已同步。以下暂停与测试记录保留历史状态；本次自动步进功能部署前已保存Tag16，进度1/16。

## 此前暂停记录

用户要求暂停后，已发送零速度指令并停止底盘、相机、Tag 检测、电磁传感器和临时校正程序。代码保留在主工作空间，之后需要重新启动采集环境。角反对准与采集尚未完成，参考仍为 0/16。

本轮追加部署了两项视觉调整：图像订阅只保留最新 1 帧，降低排队时延；轮廓近似容差 `polygonalApproxAccuracyRate` 从 0.03 调至 0.08。实拍 25 帧离线对比中，有效 Tag 15 位姿从 13/25 增至 25/25。编码纠错、连续 3 帧确认、30 帧采集与 5 cm 几何校验没有因此放宽。

新图像排队回归测试通过；含实拍反光边框样本的 4 项视觉测试在小车通过；本地 8 项路线测试通过。下面的 98 项完整测试和 V2 文件核对属于本轮追加调整之前的部署记录。最新源码归档为 `dist/wheeltec_reflector_redeploy_20261024_v3.tar.gz`。

暂停前的短步校正没有完成对准：0.02 m/s 测试几乎没有位移，0.05 m/s 短步也未达到目标距离；随后按用户要求全部停车退出。下次应先确认底盘低速起步响应，再继续对准与采集。

## 当前路线与停车基准

- Tag 16 是 0 m，Tag 15 是 0.5 m，依次递减，Tag 0 是 8 m。
- 角反中心的地面投影对准停车点；角反中心在相机镜头水平后方 37.5 cm，左右偏移 0。
- 起点角反对准 Tag 16，摄像头观察前方 Tag 15。采集目标 15 时观察 14，依次类推，目标 1 观察 0。
- 需要采集目标 16～1 共 16 个视觉参考。目标 0 没有前方辅助 Tag，最后 0.5 m 使用里程计。
- 巡航速度 0.2 m/s，每段 0.5 m，中间停车点确认停稳后等待 5 秒。
- Tag 家族为 tag36h11，黑色外框实际边长 50 mm；图像为 640×480。
- 当前软件不做倒车或到站往返微调。视觉检查到站误差，并据此补偿下一段。末站里程计误差不代表对地面 Tag 的真实误差，需尺量验收。

## 程序与数据位置

小车地址：`wheeltec@192.168.0.100`。

- 工作空间：`/home/wheeltec/wheeltec_ros2`
- 任务源码：`/home/wheeltec/wheeltec_ros2/src/tag_distance_mission`
- 参数：`/home/wheeltec/wheeltec_ros2/src/tag_distance_mission/config/mission.yaml`
- 旧相机标定：`/home/wheeltec/wheeltec_ros2/calibration/tag_distance_mission/stations.yaml`
- 新角反参考：`/home/wheeltec/wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml`
- 本次部署日志：`/home/wheeltec/wheeltec_ros2/log/redeploy_20261024`
- 部署前备份：`/home/wheeltec/wheeltec_deploy_backup_20261024_1140/before_redeploy.tar.gz`

新角反文件只继承原已核实的相机参数，不继承旧版 Tag 0/1 停车参考。相机安装、镜头参数或纸上尺寸改变后，必须先重新核实标定。

## 1. 登录与加载环境

```bash
ssh wheeltec@192.168.0.100
source /home/wheeltec/wheeltec_ros2/install/setup.bash
```

每个新终端都需要执行 `source`。这里使用主工作空间 `install`，不需要旧的 `install_reflector_test`。

## 2. 启动采集传感器

先查看当前节点，避免重复启动：

```bash
ros2 node list
```

本次验证的四个业务节点为 `/wheeltec_robot`、`/usb_cam`、`/em_line_sensor_node` 和 `/distance_tag_detector`。若这些节点已在运行，直接进入下一步。

若采集环境没有运行，在终端 A 执行并保持该终端打开：

```bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash
ros2 launch tag_distance_mission teach_sensors.launch.py
```

默认设备：底盘 `/dev/wheeltec_controller`，相机 `/dev/video0`，电磁模块 `/dev/ttyUSB0`。该 launch 只启动硬件与视觉，不启动自动行驶控制器。

## 3. 逐点采集

终端 B：

```bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash
ros2 run tag_distance_mission distance_teach \
  --calibration-file /home/wheeltec/wheeltec_ros2/calibration/tag_distance_mission/stations.yaml
```

1. 角反中心投影对准 Tag 16 中心，车头朝 Tag 15，车身沿电磁线摆正。导线通电，摄像头完整看到 Tag 15。
2. 停稳后按回车，等待“已保存 Tag 16”。每站采集 30 帧稳定观测。
3. 人工将角反对准 Tag 15 中心，此时摄像头应看到 Tag 14。按回车采集下一站。
4. 重复到角反对准 Tag 1、摄像头看到 Tag 0。共 16 个参考；不采集目标 Tag 0。
5. 全部完成后输入 `q` 退出。向导不会自动移动车辆。

输入 `p` 查看进度；`r 16` 选择重采目标 16，再按回车才采集；`q` 保存已有进度并退出。中断后运行同一条命令继续。等待原因会提示缺少里程计、未检测到线、Tag 不稳定等；未保存的站不会自动跳过。

## 4. 正式启动前，切换传感器环境

先退出采集向导。若传感器由终端 A 启动，在该终端按 Ctrl+C 结束，再重启为只提供硬件数据的模式：

```bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash
ros2 launch tag_distance_mission teach_sensors.launch.py start_detector:=false
```

如果采集传感器由本次部署后台启动，先在任意终端读取并确认专用进程号：

```bash
cat /home/wheeltec/wheeltec_ros2/log/redeploy_20261024/sensors.pid
```

可用下面的命令只结束该部署启动的传感器 launch，然后再执行上面的硬件启动命令：

```bash
kill -INT "$(cat /home/wheeltec/wheeltec_ros2/log/redeploy_20261024/sensors.pid)"
```

等待旧节点退出后再启动；不要并行启动两套底盘/相机/视觉节点。

## 5. 启动完整 8 m 任务

完整任务需要全部 16 个视觉参考。将角反重新对准 Tag 16，车头朝 Tag 15、摄像头看到 Tag 15，导线有效。

终端 B 启动任务环境，启动后为待机：

```bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash
ros2 launch tag_distance_mission mission.launch.py \
  references_file:=/home/wheeltec/wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml
```

终端 C 查看状态：

```bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash
ros2 topic echo /distance/status
```

另一个已加载环境的终端，在准备好实车运动后执行：

```bash
ros2 service call /distance/start std_srvs/srv/Trigger '{}'
```

需要停车时：

```bash
ros2 service call /distance/stop std_srvs/srv/Trigger '{}'
```

## 6. 再次运行

任务结束或报错后，先确认车辆持续静止、里程计有效：

```bash
ros2 service call /distance/reset std_srvs/srv/Trigger '{}'
```

将角反人工放回 Tag 16 的起点，摄像头看到 Tag 15、车身沿线摆正后，再调用 `/distance/start`。`reset` 只恢复待机，不会让车自动返回起点。

## 7. 只有起点参考时的单段试验

可以只完成目标 Tag 16 的采集，保持 `teach_sensors.launch.py` 全部传感器与视觉运行，然后另开终端：

```bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash
ros2 launch tag_distance_mission reflector_trial.launch.py
```

再人工确认起点姿态后调用 `/distance/start`。这一试验路线为 16→15，共 0.5 m，终点是里程计停车，验证的是起点视觉参考与单段行程；不能据此声称终点已经视觉验收。它不能与正式 `mission.launch.py` 同时运行。

## 部署验证记录

- 4 个包构建安装成功：`serial`、`usb_cam`、`em_line_sensor`、`tag_distance_mission`。
- 初次部署时，155 个源文件与 V2 部署包逐字节一致；21 个任务模块、配置和 launch 安装文件与源码一致。
- 任务程序 98 项测试全部通过，包含隔离 ROS 话题中的完整 8 m 路线、停留、复位和采集，耗时约 204 秒。
- 相机驱动 3 组 CTest 通过；电磁驱动 2 组 CTest 通过。巡线转向的两条旧断言原先依赖 0.50 的减速系数，但默认值已为 0.45。本次在测试中显式设置 0.50 的测试参数后复测通过，生产控制代码和现用默认值未因此改动。原失败与复测日志均保留。
- 15 秒实车静态检查：里程计 303 条、电磁数据 754 条、图像 402 帧；640×480，图像延迟约 74～128 ms，无未来或过期图像。
- 检查时电磁 `det=0`，没有检测到 Tag。这表示设备数据链路已工作，但现场尚未满足采集条件。先通电并对准导线，让角反对准目标 Tag 16、摄像头完整看到 Tag 15，再开始采集。
- 当前角反参考进度为 0/16；旧相机标定文件保留原内容。
- 初次部署检查时采集环境在后台运行；该检查窗口内 `/cmd_vel` 发布者为 0。当前所有 ROS 业务程序已按用户要求停止。

构建和测试的原始输出在小车 `/home/wheeltec/wheeltec_ros2/log/redeploy_20261024`。部署只验证软件与静态数据链路；实际停车误差仍需后续实测。
