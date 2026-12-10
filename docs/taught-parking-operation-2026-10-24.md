# 采集位姿复现停车：操作说明

## 停车依据

正式任务使用 `use_taught_parking: true`。每站保存的完整 `camera_from_tag`（平移和旋转）是停车目标；角反位置误差是当前姿态相对采集姿态的差值。参考文件仍为：

`/home/wheeltec/wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml`

共有16个参考：目标16观察15，目标15观察14，直到目标1观察0。当前去程终止于Tag1；Tag0只用于Tag1视觉检查，不作为驶入的停车站。

先沿电磁线按里程计行驶，约提前4cm停车测量。相对采集位姿前后偏差超过2cm时，按偏差方向前进或倒车微调，单次最多4cm、速度上限0.08m/s；倒车累计最多10cm。每次调整后停稳并重新观察，最多5次，每次运动最多8秒；超过范围、丢线或传感器异常时停车报错。此前10cm提前位置未识别到Tag14，因此缩短提前量；新的双向修正仍需在现场验证。

往返任务在Tag1完成去程后沿原线直接倒车返回。回程连续使用电磁巡线和里程计，不读取沿途Tag；目标为任务启动时记录的里程计起点。抵达后以Tag16观察Tag15的起点参考做最后验位和限幅微调。

巡航0.2m/s；完成停车后等待5秒。等待中的短暂速度波动会重新确认停稳并重新计时。持续运动、失线、传感器超时、视觉超时和超差仍保持停车。复现采集点不等于证明采集点物理位置正确，精度须实车尺量。

## 逐点静态验零并确认写入

先停止运动任务，人工把角反放到当前点准确的停车位置，车身沿线摆正并保持静止。以目标Tag15为例，摄像头应看到Tag14：

```bash
source ~/wheeltec_ros2/install/setup.bash
python3 ~/wheeltec_ros2/tools/check_station_zero.py --target-tag 15 --write
```

程序先显示前后、左右、朝向的平均偏差和波动。此时可以输入：

- `s`：确认实物位置准确，重新采集一批稳定图像，更新当前点并自动备份原文件。
- `r`：重新验零，不保存。
- `q` 或直接回车：不写入退出。

只有输入`s`才会写入。确认后若车辆运动或停稳条件失效，会取消保存。写入的是 `stations_reflector_16_to_0.yaml` 中对应站点的完整相对位姿，其余点和相机参数保留。

保存后会请求 `/distance/reload_references`，让任务读取新参考并回到IDLE，不启动行驶；随后用另一批新图像复核零点。请等复核完成再手动移到下一点。改成 `--target-tag 14`、`13` 等可依次操作，支持16到1；Tag0没有视觉参考。

不加`--write`时仍是只读验零。备份保存在参考文件旁的 `reference_backups/`。如果提示保存成功但重载失败或结果未确认，文件仍保留；车辆停稳后可执行：

```bash
ros2 service call /distance/reload_references std_srvs/srv/Trigger '{}'
```

重载只接受已经停止的任务、有效停稳里程计及完整且布局一致的参考。相机参数改变时需重启完整环境。全部点确认后，人工回到Tag16起点再调用`/distance/start`。

## 日常启动命令

如果环境已由部署过程启动，**不要再运行 launch**。把小车人工放回采集的Tag16起点附近、朝向Tag15、摄像头看清Tag15、传感器对准通电导线，停稳后执行：

```bash
source ~/wheeltec_ros2/install/setup.bash
ros2 service call /distance/start std_srvs/srv/Trigger '{}'
```

查看状态：

```bash
ros2 topic echo /distance/status
```

`parking_reference: taught_pose` 表示新模式；`trimming: true` 表示当前为停车前的短距离微调。`station_error` 是本次有效视觉测量；新一轮停稳尚未测量时为null，不要将上一段 `station_offset_m` 当成本次停车误差。

中途停止：

```bash
ros2 service call /distance/stop std_srvs/srv/Trigger '{}'
```

任务结束或报错后，车辆停稳才能reset。reset会回到Tag16任务起点，**不会从中间站续跑**。人工放回Tag16后再start。

## 环境未运行时

只在确认没有旧任务实例后执行。终端一：

```bash
source ~/wheeltec_ros2/install/setup.bash
ros2 launch tag_distance_mission teach_sensors.launch.py start_detector:=false
```

终端二：

```bash
source ~/wheeltec_ros2/install/setup.bash
ros2 launch tag_distance_mission mission.launch.py \
  references_file:=/home/wheeltec/wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml
```

启动后为IDLE，不自动行驶。`ros2 topic info /cmd_vel` 的发布者数量应为1；禁止同时启动两套mission或额外遥控速度发布器。
