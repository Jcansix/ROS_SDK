# 小车部署记录

用户指定目标：`wheeltec@192.168.0.100`，使用现有 `~/wheeltec_ros2` 工作空间。

- 源码：`/home/wheeltec/wheeltec_ros2/src/tag_distance_mission`
- 安装：`/home/wheeltec/wheeltec_ros2/install/tag_distance_mission`
- 现场标定模板：`/home/wheeltec/wheeltec_ros2/calibration/tag_distance_mission/stations.yaml`
- 上传归档：`/home/wheeltec/tag_distance_mission_20261022.tar.gz`
- SHA256：`78d099d55d27a8cb4cdb552b0237635a6da6aef9acb8f4c9ce113d84604f832d`

## 检查结果

`colcon build --packages-select tag_distance_mission` 成功：1 package finished。

加载 `~/wheeltec_ros2/install/setup.bash` 后，`ros2 pkg prefix`、三个 console executable、launch 参数解析均通过。任务和参考采集节点 import 成功。

隔离测试命令：

```bash
ROS_DOMAIN_ID=173 ROS_LOCALHOST_ONLY=1 python3 -m unittest discover \
  -s src/tag_distance_mission/test -v
```

小车执行结果：36 项测试，33 通过，3 项 OpenCV 视觉测试跳过。真实 ROS 话题/服务合成集成测试通过，状态推进到 DONE，中间 WAIT_TAG 到下一段 DRIVING 间隔约 3.04 秒。没有启动真实底盘，也没有发送真实运动指令。

## 待部署环境准备后的工作

- OpenCV 导入失败：`cv2.abi3.so: unsupported version 1025 of Verneed record`。完整视觉任务未通过运行检查；按用户先前要求不修改系统环境。
- 三站参考模板保持 `calibration_verified: false`，需要核实相机内外参、Tag 尺寸并人工采集 Tag 0/1/2。
- 原工作空间 setup 提示两条 dwb_core hook 缺失，不影响本次新包构建与任务集成测试。
- 小车系统时间明显落后于客户端日期，解包出现未来时间戳警告；未擅自修改系统时间。
- 停车精度尚未实测，不能把合成测试误差视为实车指标。

## 进入已部署工程

```bash
cd ~/wheeltec_ros2
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 pkg executables tag_distance_mission
```

现场说明位于 `~/wheeltec_ros2/src/tag_distance_mission/README.md`。该文件采用新工作空间路径作为通用示例；本次实际工作空间为 `~/wheeltec_ros2`，现场标定文件使用上面列出的路径。
