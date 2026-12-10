# Tag16→0：8 m 巡线与参考采集

当前位置定义：**Tag16＝0m起点，Tag15＝0.5m，…，Tag0＝8m终点**。车头朝运行方向前进，不是倒车。每段0.5m，Tag15～1停稳至少5秒，Tag0最终停车，巡航0.2m/s。

## 打印

使用 `print/apriltag_tag36h11_16_to_0_50mm_print_80pct_A4.pdf`，A4单面、80%缩放；或使用对应100pct文件，按100%实际大小打印。两版都按16→0排列并标出0～8m。

实际量**黑色方块外边长50mm，不含白边**，保留完整白色静区。不要使用旧PDF中的相反距离标注；Tag图案本身不变，只更新顺序和距离标签。原始0～1文件按80%打印黑框约40mm的问题已在新版修正。

## 编译

```bash
cd ~/wheeltec_ros2
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select tag_distance_mission
source install/setup.bash
ros2 pkg executables tag_distance_mission
```

应看到 `distance_teach`、`distance_record_station`、`distance_tag_detector`、`distance_mission`。

## 方便采集

新路线使用独立参考文件 `~/wheeltec_ros2/calibration/tag_distance_mission/stations_16_to_0.yaml`。不复制旧路线停车点位姿；相机和纸张尺寸核实后可继承旧相机参数。

终端1启动向导：

```bash
source ~/wheeltec_ros2/install/setup.bash
ros2 run tag_distance_mission distance_teach \
  --calibration-file ~/wheeltec_ros2/calibration/tag_distance_mission/stations.yaml
```

首次创建参考文件后停在提示处。终端2启动采集传感器：

```bash
source ~/wheeltec_ros2/install/setup.bash
ros2 launch tag_distance_mission teach_sensors.launch.py
```

如果传感器已经由助手启动，不要重复运行终端2。回到终端1：车摆在Tag16的0m理想位置、沿线摆正并停稳后按回车，保存成功再人工移到Tag15。直到Tag0的8m终点。工具不会驾驶小车。

回车采集，`r 15`选择重采后再按回车，`p`看进度，`q`退出。重新运行自动跳过已采好的站点。每次保存均备份旧文件；缺少有效线、里程计、Tag或未停稳时显示等待原因。

详细说明见 `src/tag_distance_mission/TEACHING.md`。源码支持单站取消、断点继续、显式重采及退出时子进程清理。

## 正式任务

采齐17站后退出独立视觉检测器，再运行：

```bash
ros2 launch tag_distance_mission mission.launch.py \
  references_file:=$HOME/wheeltec_ros2/calibration/tag_distance_mission/stations_16_to_0.yaml
```

启动后保持IDLE，只有调用 `/distance/start` 才会开始行驶。停止使用 `/distance/stop`；停稳后用 `/distance/reset`复位，人工放回Tag16后可再次开始。

## 验证边界

本地测试覆盖完整16段、逐站5秒、所有ID检测、位置校正、异常停车、复位、采集文件与进程管理。对应ROS与Linux测试随包提供；最新实际部署/测试结果见包内VALIDATION.md。未完成17站实车位置精度验收，需逐站尺量。
