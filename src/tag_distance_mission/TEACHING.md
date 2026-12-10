# 角反停车参考采集

以**角反中心的地面投影**为停车基准。采集目标Tag16～1共16个视觉参考：目标16观察15，…目标1观察0。最终目标0按用户选择使用里程计，不采视觉参考。正常行驶不用重复采集。完整原理见REFLECTOR.md。

采集前用尺量出0、0.5、1.0……8.0m位置，依次固定Tag16、15、14……0。**Tag16是0m起点，Tag0是8m终点**。每次把角反中心投影对准目标Tag中心，车头朝运行方向、电磁模块对准通电导线，摄像头应完整看见前方下一张Tag。角反在镜头后37.5cm，下一张Tag的理想水平前向距离约12.5cm。

## 更新程序

将新包放入 `~/wheeltec_ros2/src/tag_distance_mission` 后：

```bash
cd ~/wheeltec_ros2
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select tag_distance_mission
source install/setup.bash
ros2 pkg executables tag_distance_mission
```

应包含新命令 `distance_teach`。

## 自动步进采集：两个终端

**终端1先启动向导：**

```bash
source ~/wheeltec_ros2/install/setup.bash
ros2 run tag_distance_mission distance_teach \
  --calibration-file ~/wheeltec_ros2/calibration/tag_distance_mission/stations.yaml \
  --auto-step --from-tag 16
```

默认输出 `~/wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml`。第一次运行只从旧文件继承已核实的相机内外参、图像尺寸和Tag尺寸，**不复制旧停车点位姿，也不改旧文件**。已有输出文件则直接继续采集。继承前须确认仍为同一相机安装和镜头参数、纸上黑框实测50mm；旧文件必须 `calibration_verified: true`。

`--auto-step` 必须同时指定 `--from-tag`，表示**车辆目前实际对准的物理目标站**。启动、发现已有参考、查看进度都不会移动车辆。当前已有的 Tag16 参考会保留：车辆确认在 Tag16 时，输入 `n` 才明确前进至 Tag15；若需要重采，先输入 `r 16`，再按回车。已有参考不会被自动覆盖，也不会据文件记录猜测或跳过车辆位置。

自动步进只支持任务参数 `reference_mode: reflector_next_tag`。旧的 `tag_station` 模式请使用全人工采集；自动模式会在开始采集前拒绝不匹配的模式。

没有旧标定文件时，先复制并填写 `config/reflector_stations.template.yaml`，核实后设 `calibration_verified: true`，用 `--calibration-file 实际文件路径` 指定。工具不会把未核实的示例参数当作已标定。旧同编号站点参考不能直接改名用于角反模式。

向导首次创建文件后停在提示处，暂时不按回车。

**终端2启动采集所需传感器：**

```bash
source ~/wheeltec_ros2/install/setup.bash
ros2 launch tag_distance_mission teach_sensors.launch.py
```

默认底盘使用既有 `base_serial.launch.py`，摄像头 `/dev/video0`，电磁模块 `/dev/ttyUSB0`，图像尺寸从参考文件读取（本项目640×480）。本launch只启动驱动和Tag检测，不启动巡线控制器或任务控制器。

若这些节点已在运行，不要重复启动。可按实际情况用 `start_base:=false`、`start_camera:=false`、`start_line:=false`、`start_detector:=false` 关闭对应项。更换设备时可设置 `video_device:=...` 和 `line_port:=...`。不要同时运行导航、遥控或自动行驶任务。

回到终端1，按提示逐站采集。

## 操作示例

```text
已完成 0/16：[]；待采集：[16, 15, ..., 1]
角反目标 Tag 16，位置 0.00 m；摄像头应看到 Tag 15。请让角反中心投影对准目标 Tag 中心，车身沿线摆正并停稳，回车开始采集：
```

1. 将角反中心投影对准Tag16中心，摄像头能看到Tag15，保持静止，按回车。
2. 工具检查新鲜里程计、连续停稳至少0.5秒、电磁线有效、预期Tag的稳定新观测，默认采集30帧。
3. 新参考正常保存后显示“已保存 Tag 16”，等待2秒，再沿电磁线前进0.50m。等自动行驶完全停止，再人工精调角反投影和车身，按回车采目标Tag15（观测Tag14）。**到站后不会直接采集，也不会继续前进。**
4. 对目标15、14……1重复“人工精调→回车采集→保存→等待2秒→前进0.50m→停稳”。目标Tag1（7.5m，观察Tag0）保存后，再前进最后0.50m到终点Tag0（8m），停稳后结束；不采Tag0参考。

自动步进以本段开始时的里程计为零点，行驶0.50m；仅在教学步进中关闭视觉距离补偿，避免人工调整误差改变本段长度。正常任务仍保留原有的视觉补偿。每段运动子进程独占其巡线控制器，确认停止并结束子进程后才回到人工调整提示。过程中按 Ctrl+C 可取消；若在保存之后取消，已经保存的数据仍保留，**不会因已保存而自动发起运动**。

采集过程每两秒显示当前有效帧数和等待原因，例如缺少里程计、未检测到线、未看到目标Tag、反光导致位姿波动、任务仍在执行等。默认单站120秒超时。采集失败、取消、文件未实际更新都不会自动行驶；仍未保存时可以回车重试。若取消时参考已经落盘，需输入 `n` 明确前进，或 `r 当前编号` 后回车重采。

| 操作 | 效果 |
|---|---|
| 回车 | 当前站未保存或已选择重采时开始采集；行驶后必须先人工摆正 |
| `n` | 当前站已有有效参考时，明确授权前进一段；启动时不会替用户执行 |
| `r 当前编号` | 选择重采当前物理站；再按回车才开始。自动模式拒绝选择其他编号 |
| `c` | 仅用于行驶失败后的人工到站确认；确认后仍须再按回车才采集 |
| `p` | 显示已完成和缺少的ID |
| `q` | 退出，保留已保存数据 |
| 采集中 Ctrl+C | 取消当前站；已保存的站不丢失，不会自动行驶 |
| 提示处、等待2秒时 Ctrl+C 或输入结束 | 安全退出，保留数据 |

**行驶失败或中断可能已经走了一部分，绝不能再次按整段0.50m重试。** 向导会锁定在恢复提示，只接受 `p`、`q`，或人工移到并对准预期的下一站、确认完全停稳后输入 `c`。`c` 只确认物理到站，不触发采集；之后须再按回车。最后1→0段失败时同样需要人工到Tag0并输入 `c` 才结束。直接退出也会保留文件。

中断后先人工确认车辆实际位置，再用相应 `--from-tag 编号` 启动；此参数不是“从文件找下一个未采站”。已保存的站仍会逐站停留等待 `n` 或重采，不会静默跳站。如需返回其他站重采，先退出、人工到位，再以该站 `--from-tag` 重新启动。每次保存采用临时文件替换，并在同目录 `reference_backups/` 保留保存前的完整文件。保存时检测到另一采集器写入或标定参数改变，会拒绝覆盖并提示重试。

## 保留原来的全人工模式

去掉 `--auto-step --from-tag 16` 即为原有模式：工具只采集数据，由人工移动到下一站；启动后按文件进度跳过已有有效参考，`r 任意路线编号` 可选择重采。两种模式使用相同参考文件、采集校验和逐站备份。

## 自定义文件或路线

```bash
ros2 run tag_distance_mission distance_teach \
  --references-file ~/wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml \
  --params-file ~/wheeltec_ros2/src/tag_distance_mission/config/mission.yaml \
  --sample-count 30 --timeout 120 \
  --auto-step --from-tag 16
```

路线与间距从任务YAML读取，默认16→0、每0.5m一站。自定义参考文件时，终端2也必须传相同 `references_file:=...` 和 `params_file:=...`。

## 采完以后

退出采集环境后按REFLECTOR.md启动正式任务环境。正式任务要求完整16个映射正确的角反参考，缺失或错配会报错；运行仍需调用`/distance/start`。全人工采集模式不会移动车辆；只有明确指定 `--auto-step` 的向导会按上述规则启动单段运动。

验证边界：本地文件读写、顺序/物理起点/重采、保存后取消、部分行驶恢复、终点退出已自动测试；真实传感器、巡线和停车效果仍需现场验证。首次使用时先在安全场地验证单段。
