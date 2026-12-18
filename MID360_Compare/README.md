# MID-360 实时降噪对比

在 Ubuntu 桌面终端运行以下一条命令即可打开独立的 RViz 对比窗口。

```bash
bash /media/sf_RM-robomaster/MID360_Compare/live.sh
```

默认复用 RMUL_nav_2027 安装的 Livox 驱动、Point-LIO 和 mid360.yaml。使用原 Nav-2027 配置时在命令前加 `PROFILE=nav`。两个工程降噪默认开启，RMUL 量程上限 20 m，Nav 保留原上限。修改参数后在对应工程执行 `bash nav.sh all` 并重启。正式导航仍用原工程的启动命令，不需要启动此窗口。

## 接入

本机 Ubuntu22.04 已保留网卡 1 的 NAT 和 SSH 转发。网卡 2 桥接到电脑内置的 Realtek PCIe GbE Family Controller 有线网口。Ubuntu 的 MID360-LiDAR 连接按虚拟网卡 MAC 自动匹配 enp0s8，固定地址为 192.168.1.50/24，无默认网关。将雷达接到该网口，通电后运行上面的命令。窗口已打开时无需重复启动。

对比程序默认使用 ROS 域 92。检测到主机地址后，驱动等待 Livox SDK 发现 MID-360。两个导航工程的 MID360_config.json 均使用 "ip": "auto"。每次启动绑定第一台 MID-360，终端输出 [MID360] Detected IP。请在专用网口只连接一台雷达，地址应在 192.168.1.0/24 内且不与主机等设备冲突。换雷达后重启程序即可，无需改配置或编译。程序不会修改设备 IP。跨网段时需先调整网络。

运行 `bash /media/sf_RM-robomaster/MID360_Compare/network.sh` 检查主机地址和路由。以 RViz 的 Frame 计数递增确认收帧。独立对比和导航请分开运行，避免争用驱动端口。

若已有驱动或正在比赛工程中运行，请在相同 ROS 域使用 `bash live.sh --external`，避免重复启动硬件驱动。输入为 /livox/lidar 的 Livox CustomMsg，可用 `--external --topic /其他话题` 改名。关闭 RViz 退出，不关闭外部驱动。

## 读图

左侧 RAW 是原始有限坐标点，右侧 FILTERED 是同一帧经过标签、量程和自适应半径过滤后的点。Removed 包含上述过滤剔除的有限点，Invalid 单独统计非有限点。两侧按原始扫描范围统一缩放，图中坐标仅供对比。帧头不匹配时跳过，断流约 2 秒后清屏。对比模式不运行定位、底盘控制或保存点云。

## 无雷达回归测试

在本目录的两个终端中分别执行以下命令。模拟点云只在本机测试域发布。

```bash
FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/local.xml" ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=94 bash live.sh --external --topic /mid360_test/input
```

```bash
source /opt/ros/humble/setup.bash
source ~/rmul_nav_2027_build/install/local_setup.bash
FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/local.xml" ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=94 python3 check_stream.py
```
