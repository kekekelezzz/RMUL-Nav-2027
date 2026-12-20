# 实车联调 | 由自瞄转发底盘速度

独立导航保留固定目标、动态重规划、障碍停车和恢复。自瞄程序独占 STM32 串口。这里的所有实车入口都只发送平移速度，不选择 USB 设备，不启动自瞄程序，不切换电控档位。单独运行导航无法驱动车轮。

## 1　准备小电脑

将 RMUL_FixedGoal_relay.zip 传到 Ubuntu 小电脑的主目录。解压到新目录，保留原现场工程，尤其是现场的车身尺寸、膨胀半径和雷达配置。压缩包是 D 盘版本，默认前进 5 米，按 1 米方形保守检查，forward5 对障碍和未知区留 8 格、每格 0.1 米。未带入小电脑上手改的参数。

```bash
cd ~
unzip -n RMUL_FixedGoal_relay.zip
cd ~/RMUL_FixedGoal_relay
ls ~/rmul_nav_2027_build/install/local_setup.bash ~/rmul_fixed_build/install/local_setup.bash
```

沿用原来能跑的 ROS 2 Humble、Livox 驱动、Point-LIO 和独立规划控制节点。仅改 Python 和启动脚本时无需重新编译。若只缺第二个文件，运行 `bash run.sh build` 编译独立包。缺第一个文件时先核对原来可用的驱动和定位工作空间。使用原来的 MID-360 IP 配置。

## 2　先验收停车，再联调

- 保持发射机构物理断开。由电控人员核对底盘固件、速度单位、轴向、遥控接管、硬件急停及失联停车。先隔离驱动动力，在电控调试端检查收发。检查轮向时由电控固定架空底盘，确保周围无人、操作人员可立即急停。
- **关键风险**　所提供的自瞄源码中，接收超时会清空队列，主循环只有收到数据才调用 Nav2Control。导航断流时，仍可能重复发送上次非零速度。务必在隔离动力的台架上验证导航消息中断但自瞄串口仍在线、以及 USB 断开两种情况下，电控目标速度都能在规定时限内独立归零。串口在线不代表导航速度新鲜。未通过时不要落地使能，须由自瞄和电控同学核实下游失效保护。
- 实车测试只在封闭、无人、地面平整的空场低速进行。使用软质障碍，禁止真人挡车。停车优先使用硬件急停，终端回车只作正常退出。零平移不保证其他机构静止。

## 3　检查接收端

停止其他导航、雷达对比和建图进程，保留同学的自瞄程序。在与自瞄相同 ROS 环境的新终端执行下列命令。

```bash
source /opt/ros/humble/setup.bash
echo "domain=${ROS_DOMAIN_ID:-0} localhost=${ROS_LOCALHOST_ONLY:-0}"
ros2 topic info /target_pos -v
```

启动前应看到 std_msgs/msg/Int16MultiArray，订阅节点 nav_subscriber，发布者数量 0。没有该节点就先核对自瞄是否运行、域号、网络和命名空间。已有发布者时先确认并正常退出其他导航，禁止并发发送。不要运行手动发速度命令。

run.sh 会在隔离导航到域 94 之前记录当前终端的 ROS_DOMAIN_ID 和 ROS_LOCALHOST_ONLY。若自瞄使用其他设置，用 AUTOAIM_DOMAIN_ID 和 AUTOAIM_LOCALHOST_ONLY 单独指定转发端，取值与自瞄实际环境一致。自瞄应当是测试网络上唯一的目标接收端。

## 4　无预建图的固定目标实测

先用下列命令观察。示例高度 0.30 米须换成实测值。相对坐标按启动时车头前方为 +X、左侧为 +Y，要求安装轴向已校准。示例为左侧 2 米。

```bash
cd ~/RMUL_FixedGoal_relay
bash run.sh forward5 --observe --height 0.30 --goal 0 2
```

确认图中目标、朝向、通道、点云和定位正确，能持续 TRACK。用 Ctrl+C 退出观察。进行实车联调时保持自瞄运行。

```bash
bash run.sh forward5 --drive --height 0.30 --goal 0 2
```

1. 核对目标、雷达高度和保护条件后输入 CHECK。转发进程等待自瞄订阅者，建立后以约 40 Hz 发零。保持车体静止初始化。另开与自瞄同环境的终端运行 `ros2 topic echo /target_pos`，确认初始值为 [0, 0]。
2. 现场人员确认条件满足，电控确认导航档，TRACK 稳定超过 2 秒、车仍在起点后输入 ARM 并回车。此时可能立即运动。平移上限 0.12 m/s。未满足条件会拒绝使能。禁止自动输入 ARM。
3. 按回车结束。到达、传感器超时、偏离路径过远或定位跳变会结束输出。临时封路时会发零，恢复通路后可自动继续。重新启动前回到预定起点。换成 `--goal 3 0` 即前方 3 米。省略 --goal 为前方 5 米。
4. `bash run.sh drive` 使用原固定比赛地图目标，`bash run.sh field_drive` 使用另行准备的现场地图和选点。两者采用同一转发和确认流程。实验室无地图测试请用 forward5。

## 5　车未动时按顺序检查

| 现象 | 检查 |
|---|---|
| OBSERVE 或没有 CHECK | 观察模式不发布。检查是否启动了新目录里的 --drive |
| WAIT CLEARANCE、WALL 或 OBSTACLE | 当前净空检查未通过，检查盲区、障碍物和起点，不把未知区设为空地 |
| WAIT SENSOR 或 WAIT MPC | 查看 ~/forward5-94.log 和雷达、定位、规划器状态 |
| TRACK 但 /target_pos 为零 | 检查是否已明确显示允许输出，再看域 94 的 /trial/mpc 是否有有效指令 |
| /target_pos 非零但车不动 | 核对自瞄 Nav2Control rx 日志（若已启用）、串口发送、电控解码的两个速度、档位、使能和故障标志。ROS 收到不能证明电控收到 |

内部 MPC 只发 /trial/mpc。通过安全检查的地图速度按原底盘轴向转换为两项有符号整数，单位 mm/s。转发进程监视接收端和发布冲突。非零指令超过 140 ms 未更新，或导航进程断开时，转发进程尝试连续发送 8 帧零并退出。主机掉电、DDS 断开或自瞄卡死时无法保证零速送达。

## 6　无硬件回归

```bash
bash run.sh test
bash run.sh forward5 --sim --headless
bash run.sh forward5 --sim --clear --headless --goal 0 2
```

回环测试仅在本机私有测试话题上模拟接收端。仿真、回放和观察模式均不向 /target_pos 发送实车指令。测试通过不能代替电控验收。
