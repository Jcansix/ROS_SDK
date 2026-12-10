# 0～8 m 巡线任务：每隔 0.5 m 一个 AprilTag

**当前采用采集位姿复现停车模式，详见 REFLECTOR.md。** 停车基准为角反中心投影；角反位于镜头后方37.5cm、左右偏移0。目标Tag16观察Tag15，…目标Tag1观察Tag0；去程终止Tag1，Tag0仅作Tag1的视觉观测，不驶入Tag0站点。只采集目标16～1共16个视觉参考，使用独立`stations_reflector_16_to_0.yaml`。

当前路线：**Tag 16（0 m）→ Tag 15 → … → Tag 1（7.5 m）**，逐站停车并等待5秒；Tag 1 是去程终点，不前进到 Tag 0。去程及向前停车微调使用车头电磁模块。到 Tag 1 后保持车头朝前，以负线速度直接倒回 Tag 16；倒车返程以车尾模块提供速度，车头与车尾都可用时同时控制车体中心线横向位置、航向和角速度阻尼，并补偿底盘低速转向死区。回程不逐站停车、不使用中途 Tag，车速上限0.2 m/s。车尾模块丢线或过期时停车；车头辅助模块丢线时自动退回车尾单独控制。到位后再用 Tag 16/Tag 15 起点参考确认并微调。

主要参数：`route: [16, 15, ..., 0]`、`segment_m: 0.5`、`dwell_sec: 5.0`、`cruise_mps: 0.2`。`intermediate_stop_m: 0.0` 关闭此前无 Tag 中途停车模式。任务 launch 从同一个参数文件读取路线并传给视觉节点，确保 Tag 10～16 也被识别。单独运行视觉节点时默认识别 ID 0～16。

现场布置后需要采集16个角反参考，程序拒绝旧同编号参考或缺少中间站参考的路线。采集向导和部署状态见REFLECTOR.md、TEACHING.md与VALIDATION.md；尚未完成整条路线的实车精度验收。

目标停车位置误差 **≤6 cm**，需要尺量验收。代码中的视觉检查不能替代独立的实车精度测量。

## 静态验零与单点写入

部署后的 `python3 ~/wheeltec_ros2/tools/check_station_zero.py --target-tag 15` 默认只读。
增加 `--write` 后，先显示偏差，再输入 `s` 确认重新采样并保存当前点；`r` 重新验零，`q` 或回车不保存退出。
请先人工对准该点的准确停车位置并保持静止。目标15观察14，依次支持目标16～1；目标0没有视觉参考。
保存使用稳定的完整相对位姿，自动备份原文件且保留其他站点。保存后调用 `/distance/reload_references`，
在确认停稳时重载并回到IDLE，不启动行驶，再用新图像独立复核。原始位置、相机参数或Tag布局改变时须另行核实。
确认后停稳条件失效会取消写入；重载超时只报告结果未确认，不宣称成功或失败。详细操作见部署目录的 `TAUGHT_PARKING_OPERATION_20261024.md`。

## 工作方式

- 电磁巡线负责转向，沿一条直线行驶。
- 双模块固件通过 `/em_line_pair` 提供同一序号的前/后传感器读数；去程用前组，倒车微调和返程以车尾组为主。返程中车头组可用时辅助航向纠偏，车头丢线时自动退回车尾控制；车尾丢线或数据过期仍立即停车。
- Tag 1 起步返程时，允许相对起点连线最多20cm横向偏差和30°航向偏差进入低速纠偏；之后纠偏可朝理想连线收敛，保护区间覆盖起步偏差至理想连线并向外留6cm/10°余量。状态会报告起步误差与返程变化量。
- 里程计 `/odom` 计算沿本段初始航向的前进位移，接近目标时减速。
- 起点利用前方Tag15的新图像与保存的完整采集位姿比较，计算角反相对采集起点的偏差；不会自动驶入或倒回起点。
- `use_taught_parking: true`：0.50m减去本站前向偏差仅作为下一段的里程计预估。对于有视觉参考的下一站，提前0.04m停稳，再比较当前与该站采集时的完整相对位姿。此前10cm提前点未识别到Tag14，现场调整为4cm以接近已采集视角，仍需实测验证。
- 相对采集点前后偏差超过2cm时，按偏差方向低速微调：落后则前进，超前则倒车；单次最多移动4cm、速度不超过0.08m/s。每次都停稳后重新读取Tag，最多5次；倒车累计上限10cm，每次运动最多8秒。超过修正范围、丢线、传感器超时或横向/角度超限时停车报错。
- 去程目标16～1需要前方下一张Tag的新鲜稳定观测；返程不读取沿途Tag，仅在回到起点后复核Tag16/Tag15参考。采集时的位姿误差会被复现，采集参考必须由人工确认。
- Tag 15～1 停稳至少 5 秒且视觉检查通过才继续；Tag 1 停稳后开始直接倒车返程。
- 等待期间出现短暂速度波动时，继续输出零速度、清除旧视觉样本并重新确认停稳，停留时间从重新停稳后计算；不再因单次波动立即锁定错误。连续5秒无法停稳、传感器超时和位置超限仍保持停车并报错。
- 当前完整任务配置中，中间视觉站点的合成位置误差超过6cm、横向超过6cm、朝向超过10°时保持停车并报错。`max_lateral_m: 0.06` 同时用于起点、停车验收和行驶中的横向保护；放宽限制不等于主动横向纠偏。
- 回程只使用电磁巡线和里程计，不使用回程中的沿途 Tag；到达起点后复用 Tag 16 观察 Tag 15 的采集参考做最终验位和微调。Tag 0 不作为停车点。

距离以同一个车体基准点的**理想停车位置**为准，每相邻位置相隔 0.5 m；Tag 应在该位置摄像头视野内，不要求压在车体基准点正下方。视觉检查通过不能代替尺量。仅适用于直线路段；弯线需要另行定义沿线路程。

## 打印与编号

使用随交付提供的 `apriltag_tag36h11_16_to_0_50mm_print_80pct_A4.pdf`，A4、单面、明确选择 **80%**，关闭其他自动适配缩放；或者使用 `...print_100pct_A4.pdf`，按 **100% / 实际大小**打印。两种文件不要混用打印比例。

打印后量**黑色方块外边长（含黑色边框，不含白边）**，应为 50 mm，程序 `tag_size_m: 0.05`。保留外围白色静区，避免反光、折痕和胶带遮挡黑白格。

原用户提供的 80% 文件把含白边整图宽设为 62.5 mm，按 80% 打印后黑框约 40 mm；新版按黑框本身补偿，修正这一比例问题。旧纸张若实测不是 50 mm，应重新打印并重新采集参考，不能与新纸张混用一套尺寸参数。

完整位置表在 `config/route_stations.csv`：ID 16→0 m、ID 15→0.5 m、ID 14→1 m、…、ID 0→8 m。距离从Tag16起点开始累计，不要沿用旧PDF中的距离标注。

## 文件与接口

| 文件 | 用途 |
|---|---|
| `tag_distance_mission/control.py` | 不依赖 ROS 的任务状态机和距离/速度控制 |
| `tag_distance_mission/geometry.py` | 相机到车体变换、视觉位置偏差 |
| `tag_distance_mission/vision.py`、`vision_node.py` | 带采集时间戳的 AprilTag 位姿检测 |
| `tag_distance_mission/record_node.py` | 人工摆正车后记录各站参考位姿 |
| `tag_distance_mission/mission_node.py` | ROS 话题、启动/停止服务、最终速度输出 |
| `config/mission.yaml` | 0～16 路线、每段 0.5 m、每站 5 秒、速度与超时 |
| `config/route_stations.csv` | 17 个 Tag ID 与距离对应表 |
| `tag_distance_mission/route.py` | 任务与视觉检测共用路线读取及校验 |
| `config/stations.template.yaml` | 必须核实的相机标定模板，不含伪造站点参考 |
| `test/` | 几何、控制、视觉、标定及 ROS 合成数据测试 |
| `COMMANDS_CN.txt` | 底盘、电磁模块、teach_sensors、任务与倒车测试命令 |

输入：`/odom`、`/em_line`、`/distance/follow_cmd`、`/distance/tag_0/pose` 等。

输出：`/cmd_vel`、JSON 字符串 `/distance/status`。

服务：`/distance/start`、`/distance/stop` 和 `/distance/reset`，类型均为 `std_srvs/srv/Trigger`。

状态：`IDLE → SETTLING → WAIT_TAG → DRIVING → … → Tag 1停靠 → RETURN_DRIVING → RETURN_HOME → DONE`。去程每站检查位姿并停留5秒；返程负速度巡线，直到里程计回到启动记录的位置，再以Tag16观察Tag15的原始参考验位。异常进入 `ERROR` 并持续输出零速度；停稳后可调用 `/distance/reset` 回到 `IDLE`。再次出发前把车放回 Tag 16。

## 工作空间构建

本机实际部署目录是小车 `~/wheeltec_ros2/src/tag_distance_mission`，复用已有驱动。

```bash
source /opt/ros/humble/setup.bash
source ~/wheeltec_ros2/install/setup.bash
cd ~/wheeltec_ros2
colcon build --packages-select tag_distance_mission
source install/setup.bash
```

依赖 ROS2 Humble、numpy、PyYAML、带 ArUco/AprilTag 支持的 OpenCV、cv_bridge，以及已有 `em_line_sensor`。环境安装与修复单独处理。

## 现场布置与相机标定

1. 沿线标出 0、0.5、1.0、…、8.0 m 共 17 个理想车体停车位置，选车体固定点作为测量基准。
2. 按位置表固定Tag0～16。角反对准目标16～1时，摄像头应完整看见前方下一张Tag；Tag0只作为Tag1的观测Tag，车不驶入Tag0位置。电磁导线连续覆盖整条路线。
3. 复制模板作为可写的现场标定文件：

```bash
mkdir -p ~/wheeltec_ros2/calibration/tag_distance_mission
# 仅首次创建；不要覆盖已采集的现场参考文件。
cp -n ~/wheeltec_ros2/src/tag_distance_mission/config/reflector_stations.template.yaml \
   ~/wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml
```

4. 核实并修改该文件中的 Tag 黑色正方形边长、640×480 对应相机内参/畸变、`camera_frame` 和 `base_from_camera`。后者是**相机光学坐标到车体坐标**的 4×4 变换，包含安装位置与朝向。
5. 模板内参来自旧 `grid_line_mission`，与仓库 `usb_cam/config/camera_info.yaml` 不同，不能直接认定适合现场相机。模板外参也是示例值。核实后才能设置 `calibration_verified: true`。

每次改变相机安装、镜头设置、图像分辨率、内参或 Tag 尺寸，应重新采集全部站点参考。新布局使用独立的 `stations_reflector_16_to_0.yaml`，保留旧路线文件作为备份。确认内参/外参后才设置 `calibration_verified: true`；模板内的空 `stations` 必须通过实际示教填充。

## 采集角反停车参考

**推荐使用新交互向导 `distance_teach`**：按回车顺序采集，自动跳过已完成站点，支持 `r 编号` 重采、`q` 退出和断点继续。两终端启动步骤见同目录 **TEACHING.md**。首次可用 `--calibration-file` 继承旧文件中已核实的相机参数，只创建新路线空参考，不复制旧站点。

以下为单站命令方式。角反目标与观测Tag必须分别指定；新单站采集器检查电磁线与任务状态，保存后自动退出。

分别启动现有底盘、摄像头、电磁传感器驱动。只需底盘 `/odom`，不要求 EKF 或 IMU 滤波。

```bash
ros2 launch turn_on_wheeltec_robot base_serial.launch.py
# 另开终端；video_device 以现场实际设备为准
ros2 run usb_cam usb_cam_node_exe --ros-args \
  --params-file ~/wheeltec_ros2/install/usb_cam/share/usb_cam/config/params.yaml \
  -p video_device:=/dev/video0 -p image_width:=640 -p image_height:=480
# 再开终端；别名未配置时指定 ESP32 实际串口，不能误选底盘口
ros2 launch em_line_sensor em_line_sensor.launch.py port_name:=/dev/ttyUSB0
```

本工程的任务 launch 不重复启动这些硬件驱动。采集阶段不用启动任务节点或巡线控制器。

启动视觉检测器：

```bash
ros2 run tag_distance_mission distance_tag_detector --ros-args \
  -p references_file:=$HOME/wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml
```

把角反中心投影人工对准Tag16中心，车身沿线摆正、摄像头看Tag15，保持静止后执行：

```bash
ros2 run tag_distance_mission distance_record_station --ros-args \
  -p references_file:=$HOME/wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml \
  -p tag_id:=16 -p observation_tag_id:=15
```

下一站目标15观察14，依此直到目标1观察0；目标0不采视觉。推荐直接用向导自动选择对应关系。每站要求新鲜里程计、有效电磁线、30帧稳定观测，保存前检查角反几何偏差。重采加`overwrite:=true`，旧文件自动备份。

确认所有参考齐全（这一步不让车运动）：

```bash
python3 - <<'PY'
from pathlib import Path
from tag_distance_mission.references import load_calibration
from tag_distance_mission.route import load_route
from tag_distance_mission.reflector import layout_parameters, reference_stations, validate_layout
from tag_distance_mission.route import load_mission_parameters
root = Path.home() / 'wheeltec_ros2'
params_file = root / 'src/tag_distance_mission/config/mission.yaml'
route = load_route(params_file)
layout = layout_parameters(load_mission_parameters(params_file))
document = load_calibration(root / 'calibration/tag_distance_mission/stations_reflector_16_to_0.yaml',
                            reference_stations(route, layout['reference_mode']))
validate_layout(document, route, layout)
print('All required reflector references are valid')
PY
```

## 执行任务

先退出单独运行的视觉检测器，把车摆回 Tag 16 起点。保留硬件驱动。

```bash
ros2 launch tag_distance_mission mission.launch.py \
  references_file:=$HOME/wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml
```

该 launch 启动新视觉检测器、复用的 C++ 电磁巡线控制器及任务节点。巡线控制器只输出 `/distance/follow_cmd`，不会直接驱动车轮。不要同时运行旧巡线任务、两点循环、导航或遥控；最终 `/cmd_vel` 应只有任务节点一个发布者。

此时车保持 `IDLE`，检查状态：

```bash
ros2 topic echo /distance/status
```

**以下启动服务会让车自动运动：**

```bash
ros2 service call /distance/start std_srvs/srv/Trigger '{}'
```

停止服务：

```bash
ros2 service call /distance/stop std_srvs/srv/Trigger '{}'
```

### 重复测试：完成或报错后复位

小车停稳后调用（复位本身不运动，也不自动返回起点）：

```bash
ros2 service call /distance/reset std_srvs/srv/Trigger '{}'
```

返回 `success=True` 表示已回到 `IDLE`。人工将车放回 Tag 16，保持静止、标记可见且巡线传感器检测到线，然后只调用一次：

```bash
ros2 service call /distance/start std_srvs/srv/Trigger '{}'
```

复位允许 `DONE`、`ERROR`、`IDLE` 状态；要求新鲜有效里程计，连续至少 `settle_sec`（默认 0.5 秒）、至少 3 个不同时间戳的静止反馈。运动中或任务仍在执行时拒绝复位；若需中止正在执行的任务，先 `/distance/stop`，停稳后再 `/distance/reset`。

复位清除任务进度、错误信息和旧观测，保留路线、速度、参考。下一次启动检查角反目标16对应的观测Tag15；复位不清零底盘里程计、不删除参考。

去程中间站停稳满5秒、对应观测Tag检查通过且电磁线有效才继续。返程按电磁线和里程计直接倒车；沿线丢失或里程计越界会停车报错。

丢线、传感器过期、里程计跳变、偏离直线、速度来源冲突、行驶超时都触发停车。进程崩溃/断网的最终停车能力仍依赖底盘自身速度命令超时机制，现场需确认该机制；软件停止服务不替代实体急停。

## 测试和验收

本地纯逻辑/图像测试：

```bash
python3 -m unittest discover -s src/tag_distance_mission/test -v
```

Windows 无 ROS 时，ROS 集成测试自动跳过。其他测试不依赖小车。

Humble 环境下运行合成数据集成测试：

```bash
source ~/wheeltec_ros2/install/setup.bash
cd ~/wheeltec_ros2
ROS_DOMAIN_ID=173 python3 -m unittest discover \
  -s src/tag_distance_mission/test -p 'test_ros*.py' -v
```

测试会启动真实任务 ROS 节点，用模拟传感器通过真实话题/服务走完整状态流程；所有话题强制重映射到测试命名空间，不启动底盘驱动，不向真实 `/cmd_vel` 发指令。随后可运行 `colcon test --packages-select tag_distance_mission` 和 `colcon test-result --verbose`。

新增测试覆盖 0～16 完整路线、每站 5 秒、16 段距离补偿、最终 8 m 停车与所有 ID 图像识别。完整 8 m ROS 合成测试通常需两三分钟；当前本机无 ROS，需部署后在 Humble 环境执行，不能把本地模拟视为实车验收。

实车逐站尺量停车误差，标定底盘 `odom_x_scale` 和任务 `stop_allowance_m`。默认最低速度 0.015 m/s 只是初值，需要验证底盘能否稳定运动。长期不到点通常应检查最低速度、里程计比例；过冲应检查减速距离、停车提前量和制动响应。

建议重复记录各站实际停车误差，逐次满足 ≤5 cm，另外记录最大误差、平均误差和重复性。相机检查通过只代表相对已标定参考的一致性，不能代替尺量。遇到系统性超限，应检查相机标定/参考点、里程计比例及打滑，而不是扩大验收阈值。
