# 小车视觉环境修复记录

修复目标：`wheeltec@192.168.0.100` 上原 AprilTag 与新距离任务使用的 Python/OpenCV 环境。

## 已确认的原因

- `/usr/local/lib/python3.10/dist-packages/opencv_python-4.10.0.84.dist-info/RECORD` 登记的 129 个文件中，`cv2/cv2.abi3.so` 校验失败，导致 ELF 版本记录错误。
- `dpkg -V libunwind8` 显示 `/usr/lib/aarch64-linux-gnu/libunwind.so.8.0.1` 校验失败，系统 OpenCV 导入时报告 invalid ELF header。
- 根分区 `/dev/mmcblk1p2` 的 EXT4 存在目录校验错误。`dwb_core/share/dwb_core/hook` inode 为 1959311，与内核日志中的目录错误相符；该目录重命名也报 EBadMsg。
- 可用空间约 16 GB，问题不属于磁盘空间耗尽。小车无可用外网路由，修复包经本机下载后 SCP 传输。

## 已执行修复

1. 备份原损坏库，以及 grid_line_mission、em_line_sensor、tag_distance_mission 三个源码包。
2. 从 Ubuntu 软件包源下载原版本 `libunwind8_1.3.2-2build2.1_arm64.deb`，核对 APT 元数据 SHA256 后用 `dpkg -i` 重装。
3. 从 PyPI 镜像下载原版本 ARM64 `opencv_python-4.10.0.84` wheel，按 PyPI 官方元数据核对 SHA256，只提取并替换损坏的 `cv2.abi3.so`。其余 OpenCV 文件未改动。
4. 未修改 numpy、ROS、现场标定值；未启动底盘运动。

校验值：

- libunwind deb：`5e8e4a3139c8329d5536a08bf26a56c741dc2e41a3f25c318ad46afe35dc68b6`
- OpenCV wheel：`09a332b50488e2dda866a6c5573ee192fe3583239fb26ff2f7f9ceb0bc119ea6`
- 恢复后的 cv2.abi3.so：`33b55ad0d9717ac0c722b8328f0160dbe9c6315a615f7c0c6ff1254343f79dd1`

## 验证

- 默认 `/usr/bin/python3` 能加载 OpenCV 4.10.0，ArUco 可用。
- 系统备用 OpenCV 4.5.4 可加载，libunwind 包校验通过。
- 新旧视觉模块导入、cv_bridge 图像往返转换通过。
- 新工程小车端 36 项测试全部通过，包括真实 ROS 合成流程与三项图像测试；原工程 23 项全部通过。
- 新视觉节点使用临时合成标定完成构造检查；真实 stations.yaml 仍保持未标定状态。

小车备份及日志：`/home/wheeltec/env_repair_20261022/`。
本机额外源码备份：`C:/Users/wang/AppData/Local/Temp/wheeltec-env-repair-20261022/missions-before-repair.tar.gz`。

## 尚未修复：根分区文件系统

应用库修复不等于文件系统健康。坏目录无法在线恢复，`source install/setup.bash` 仍可能提示 dwb_core 的两个 hook 不存在。

不要在已挂载的根分区上运行 e2fsck 修复，不要盲目使用自动确认选项。

建议的离线流程：

1. 备份重要数据；若条件允许，在另一台机器上先对存储卡做完整镜像。
2. 正常关机后取出系统存储卡，在另一台 Linux 电脑或可访问块设备的 Linux 救援环境中连接。
3. 用 `lsblk -f` 核对容量、分区与设备身份；设备名在另一台机器上可能变为 `/dev/sdX2`，不得照抄小车上的 `/dev/mmcblk1p2`。
4. 卸载该卡全部已挂载分区；只对确认的 EXT4 根分区运行 `sudo e2fsck -f -D <实际根分区设备>`，阅读修复提示。执行前必须确认目标不是电脑自己的系统盘。
5. 检查完成后重新检查文件系统结果，再插回小车启动，检查 dmesg、系统库校验和视觉测试。若错误再次出现，进一步检查存储介质和供电，考虑更换卡并从可信镜像恢复。

离线步骤需要现场操作，当前 SSH 会话没有进行关机、重启或离线修复。
