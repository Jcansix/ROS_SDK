# 0～8 m 程序和打印文件交付说明

本次只完成本地准备，尚未部署到小车。不要直接使用旧1m路线的参考文件启动新路线。

## 打印

`print/apriltag_tag36h11_0_to_16_50mm_print_80pct_A4.pdf`：基于原文件版式，17张A4，ID0～16，按80%打印后黑色方块50mm。

`print/apriltag_tag36h11_0_to_16_50mm_print_100pct_A4.pdf`：正常100%实际大小打印，黑色方块50mm。

两份选一份使用；关闭自动适配页面等额外缩放，单面打印。最终以尺量为准：**黑色方块外边长50mm，不含白边**。保留完整白边，不要用反光胶带覆盖图案。

原输入PDF把含白边整图当成尺寸基准，按80%打印时黑框约40mm，新文件已修正。若旧纸张黑框不是50mm，不能直接复用其姿态参考。打印脚本和验证报告也包含在交付包中。

## 路线

| Tag | 车体理想停车位置 |
|---|---|
| 0 | 0.0 m |
| 1 | 0.5 m |
| 2 | 1.0 m |
| 3 | 1.5 m |
| 4 | 2.0 m |
| 5 | 2.5 m |
| 6 | 3.0 m |
| 7 | 3.5 m |
| 8 | 4.0 m |
| 9 | 4.5 m |
| 10 | 5.0 m |
| 11 | 5.5 m |
| 12 | 6.0 m |
| 13 | 6.5 m |
| 14 | 7.0 m |
| 15 | 7.5 m |
| 16 | 8.0 m |

每相邻两个理想车体停车位置相隔0.5m。Tag固定在该位置车停稳时摄像头能完整看见的位置。车头方向始终一致，沿直线电磁线前进。

速度0.2m/s；每站里程计减速停车，Tag检查位置并补偿下一段距离。Tag1～15停稳至少5秒才继续，Tag16完成后保持停车。保留start/stop/reset服务；无自动后退。

## 部署（小车准备好后）

1. 备份小车原 `~/wheeltec_ros2/src/tag_distance_mission` 和标定文件。
2. 将交付包中的 `src/tag_distance_mission` 放到小车 `~/wheeltec_ros2/src/`。
3. 在小车编译：

```bash
cd ~/wheeltec_ros2
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select tag_distance_mission
source install/setup.bash
```

小车之前有系统时间异常导致增量构建沿用旧文件的情况。更新后检查真实安装模块及路线：

```bash
python3 - <<'PY'
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from tag_distance_mission.control import Settings
from tag_distance_mission.route import load_route
assert Settings().route == tuple(range(17))
path = Path(get_package_share_directory('tag_distance_mission')) / 'config/mission.yaml'
assert load_route(path) == tuple(range(17))
print('Installed route is Tag 0 through Tag 16')
PY
```

4. 按包内README创建独立的 `~/wheeltec_ros2/calibration/tag_distance_mission/stations_8m.yaml`，核实相机参数、Tag尺寸，人工采集0～16共17个停车参考。不要把原Tag1位于1m的布局直接用于新路线；现在Tag1是0.5m、Tag2才是1m。
5. 驱动启动方式、参考采集和任务命令见 `src/tag_distance_mission/README.md`。准备完成后启动launch保持IDLE，等待用户下发start；不要自动行驶。

## 验证边界

本地64项测试通过，3项真实ROS集成测试跳过。完整16段到8m、每站5秒、检测所有ID及异常停车均有本地自动测试；两个PDF共34页均渲染识别验证。新版尚未进行小车ROS或实车验证。达到5cm停车精度仍需逐站尺量验收。
