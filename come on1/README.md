# come on1 · 自定义方向和距离的动态重规划测试

**第一次上车请先看 [实车测试手册](实车测试手册.md)**，按拉取、编译、仿真、观察、架空联调和落地测试的顺序操作。

本工程仅测试动态重规划，不接收比赛决策或目标编号。以 YH 原版为基础，通过实时点云建图，不加载 PCD。启动测试时记录一次里程计位置和朝向，默认目标为当时车体正左方 2 m。绕障时保留这个终点，重新启动一轮会重新取起点。

在终端 B 用 `bash run.sh observe 右 1.5` 预览右移 1.5 米。也可用 `左`、`前`，或英文 `left`、`right`、`forward`。方向和距离要一起填写，距离单位为米，需大于 0.15 米。实车按下方流程将 `observe` 换成 `drive`，**方向和距离要重新填写**。省略两项会恢复默认左移 2 米。

## 运行顺序

Ubuntu 22.04、ROS 2 Humble，沿用 YH 的 Livox SDK2、PCL、Eigen、OSQP 0.6.3 等依赖，另需 Python 3 的 PyYAML、rclpy、sensor_msgs_py。每个终端进入同一个 `come on1` 目录。目录含空格，路径要加引号。

1. 首次使用或修改源码、配置后编译，再跑隔离测试。

   ```bash
   bash run.sh build
   bash run.sh test
   ```

   脚本把源码复制到 `~/come_on1_build/src` 编译，避免目录空格影响 ROS 工具。只编辑原工程。测试使用本机 ROS 域 85，模拟 Livox、IMU、里程计和底盘，在测试话题模拟自瞄。不会打开硬件或向真实自瞄发布速度。

2. 终端 A 启动传感器、Point-LIO、规划、MPC 和 RViz。保持车辆静止完成初始化。此命令不启动速度转发。

   ```bash
   bash run.sh start
   ```

3. 终端 B 先观察。无需启动自瞄，无需输入雷达高度。检查 RViz 的地图和 `/planned_path`，目标应位于指定方向。使用障碍物测试路径变化，检查封路后轨迹清空、撤掉后恢复。按回车结束观察，保留终端 A。

   ```bash
   bash run.sh observe
   ```

4. 仅在确认实际车体朝向、速度轴、硬件急停和下位机断流停车均有效后做实车测试。首次联调先架空底盘，关闭发射机构，检查方向、急停和断链。场地清空，急停由现场人员掌握。保留终端 A，单独启动队友的自瞄程序。确认没有其他导航在发布 `/target_pos`。终端 B 运行以下命令后，满足输入条件就会自动下发速度。

   ```bash
   bash run.sh drive
   ```

   自瞄域默认沿用终端原来的 ROS_DOMAIN_ID 和 ROS_LOCALHOST_ONLY，未设置时均为 0。如自瞄使用其他域，请在相同环境运行，或通过 AUTOAIM_DOMAIN_ID 和 AUTOAIM_LOCALHOST_ONLY 指定。测试导航独占本机域 84，85 留给仿真。一次只运行一个 observe 或 drive。

5. **停车**　终端 B 按回车或 Ctrl+C。另一个终端也可在本目录发独立软件急停。

   ```bash
   bash run.sh stop
   ```

   急停结束本轮，清除障碍也不会自行恢复。确认底盘已停再关闭终端 A。软件急停依赖进程和通信，发生异常立即使用硬件急停。比赛编号 0 不再承担急停功能。

## 改动和边界

| 位置 | 行为 |
| --- | --- |
| `src/path_planning/src/path_planning_node.cpp` | 保留 YH 起点向外搜索五圈和临时清除起终点膨胀格，实际障碍格保留。引入 try2 检查剩余轨迹，失效先清空，再从当前位置规划。无路时零速等待地图或起点变化。 |
| `src/path_planning/config/path_planning.params.yaml` | 关闭预载 PCD。保留 0.1 m 网格、4 格膨胀和原版高度范围。原版点云地图更新最短间隔 0.5 s。未观测区默认可规划，柱子遮挡处仍可能漏检。 |
| `src/path_planning/include/traj_optmizer.hpp` | MINCO 读取 MPC 同一份 `max_lin_speed`，0.7 m/s 对应 7 格/s。里程计收到不足 0.2 s、速度有效且实际起点在首段走廊内时，继承连续位置和限幅后的速度。否则沿用栅格起点和零初速。原路径失效时仍先发零速，分段备用轨迹仍在拐点停车。 |
| `src/small_point_lio/config/mid360.yaml` | 开启自适应半径降噪，搜索半径为 0.08 + 0.015 × 距离，最高 0.25 m。至少有一个其他邻点才保留。孤立的真实细小物体也可能被过滤，成簇噪声可能保留。 |
| `src/go_go_go/src/go_go_go_node.cpp` | 保留 YH MPC、车体系转换和 0.15 m 到达阈值。每轮和重规划后从零重新限幅。内部速度携带对应轨迹时间戳。移除比赛编号订阅和直接串口初始化。 |
| `left2.py`、`aim_relay.py` | 仅 drive 通过 FixedGoal_relay 方式转发 `/target_pos`，要求单一发布者和自瞄 `nav_subscriber`。两个有符号整数为前、右方向 mm/s，向左为负。速度上限统一读取 `src/go_go_go/config/go_go_go.params.yaml`，沿用 0.7 m/s、0.8 m/s²。 |
| `/come_on1/estop` | 独立 Bool 急停。非零速度 140 ms 未更新时转发器退出并尝试发 8 帧零速。已发目标后，里程计或 MPC 中断超过 0.35 s、地图更新中断超过 1.1 s 结束本轮。链路断开时无法保证零速抵达电控。 |

**雷达自动识别**　已移植 FixedGoal_relay 复用的 Livox 驱动。首次更新要重新执行 `bash run.sh build`。在 `src/livox_ros_driver2/config/MID360_config.json` 中，雷达 IP 设为 `auto`，小电脑连接雷达的网卡仍需配置为 `192.168.1.50`。只保留一条雷达配置。驱动采用 SDK 最先发现的有效 MID-360，本次运行期间不会自动切换到另一台。多车共用网络时请先核对识别出的 IP。

启动后，`[MID360] Waiting for SDK discovery` 表示正在等待，`[MID360] Detected IP ...` 表示已识别设备。另开终端检查点云和 IMU 到达频率，每条 hz 命令用 Ctrl+C 结束后再执行下一条。

```bash
source /opt/ros/humble/setup.bash
source ~/come_on1_build/install/local_setup.bash
export ROS_DOMAIN_ID=84 ROS_LOCALHOST_ONLY=1
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
```

**实车标定**　原版 `src/small_point_lio/launch/small_point_lio.launch.py` 中 base_link 到 livox_frame 的 z 为 0.30 m。你给出的雷达离地实测是 0.34 m，要核对 base_link 原点到地面的距离再判断。两者使用的参考点可能不同。本次保留原版标定。依然保留原版按需保存 PCD 的功能。

## Ubuntu 隔离验证记录

- 5 个 ROS 2 包编译通过。合成 20,200 个点，关闭降噪保留 20,200，开启后保留 20,000。另加贴墙的 10 个有邻点的噪声，仍保留这 10 个。
- 持续发布比赛编号 0，订阅数为 0，收到非零左移速度。完全封路后零速，撤掉障碍后恢复。独立急停后不恢复。
- 修改前后各跑 5 次左移 2 m 的闭环仿真。在向左位移达到 0.06 m 后，向配准点云加入 (0.02, 1.22) m 的障碍点，降噪另测。理想底盘按每步 0.1 s 积分，均为 5/5 到达。下表只描述这一场景，调度时序会影响结果。

| 5 次均值 | 修改前 | 修改后 |
| --- | ---: | ---: |
| 遇障重规划首点与当时里程计的位置差 | 6.96 cm | 0.00 cm |
| 首点与当时里程计的速度差 | 0.600 m/s | 0.000 m/s |
| 模拟行驶时间 | 5.00 s | 4.74 s |
| 终点误差 | 13.95 cm | 13.64 cm |
| 车中心到障碍点的最近距离 | 64.49 cm | 62.13 cm |

- 新版 5 次中车中心距障碍点最近的一次约 59.18 cm。该距离没有扣除车身尺寸。轨迹衔接误差仅衡量参考轨迹首点，无法据此推算实际制动距离或车体顿挫。
- 模拟自瞄收到速度和退出零速。尚未验证实际自瞄串口、下位机、实车制动距离或运动障碍预测。
