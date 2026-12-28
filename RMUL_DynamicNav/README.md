# RMUL 独立动态导航 · 操作手册

这个目录用于在 Ubuntu 22.04 / ROS 2 Humble 上测试固定相对目标。小车根据实时点云绕行，整条路被封住时停车，通路恢复后再跟踪新轨迹。**仿真和模拟接收端已验证，实车串口、底盘执行和制动距离仍需现场验收。**

[下载现场手册 PDF](output/pdf/RMUL-DynamicNav-Guide.pdf) · [改动原理和测试数据](CHANGES.md) · [RViz 逐帧记录](results/rviz_trace.csv)

## 1　从小电脑更新

在原 Git 仓库中运行。看到本地修改时先保留，若拉取报冲突就停下，别用强制重置。

```bash
cd ~/YH_Sentry_nav_2026/RMUL2027/RMUL-Nav-2027
git status --short
git pull --ff-only origin main
cd RMUL_DynamicNav
bash run.sh build
bash run.sh check
```

看到 `2 packages finished` 和最后一行 `PASS forward5` 再继续。这个目录只进一次。旧工程里的同名脚本没有本次改动。已有这次的 C++ 编译结果时，日常使用直接从下节开始。

<details>
<summary>首次安装、找不到目录或缺少依赖</summary>

不想动有本地改动的旧仓库，可以换一个空目录克隆。

```bash
cd ~
git clone --branch main https://github.com/kekekelezzz/RMUL-Nav-2027.git RMUL-Nav-2027-test
cd ~/RMUL-Nav-2027-test/RMUL_DynamicNav
```

- 需要 ROS 2 Humble、colcon、RViz2、Eigen、PCL、OSQP 开发库、Python 3、NumPy、SciPy、PyYAML，以及原工程能运行的 Livox 驱动与 Point-LIO。用在小电脑上已经跑通雷达的环境即可。
- 检查 `ls ~/rmul_nav_2027_build/install/local_setup.bash`。未安装原工作空间时，在当前目录执行 `(cd ../RMUL_nav_2027 && bash nav.sh all)`。这会构建原工程的依赖，须先装好其硬件 SDK 和 ROS 依赖。已有工作空间可跳过此步。
- 运行 `bash run.sh build` 只编译本目录的两个 C++ 包，输出到 `~/rmul_dynamic_build`。不要在仓库根目录混编同名包。换目录重新克隆时，如果 CMake 报旧源码路径不匹配，先把原构建目录改名保留，再编译。
- `run.sh` 会加载环境。仿真使用合成扫描，不需要真雷达，也不连接串口。真实观测沿用原驱动的 MID-360 网络配置。

</details>

## 2　先做两项软件测试

每条命令独立运行。测试时无需启动自瞄。

```bash
bash run.sh sim
```

看 RViz 右侧。`COUNTDOWN` 倒数结束后蓝色车体开始移动，先绕开移动障碍，再等横墙消失。到达后用 `Ctrl+C` 或关闭 RViz 退出。默认图形仿真限速 0.48 m/s，实车限速 0.12 m/s。

| 绕开移动障碍 | 完全封路，输出零速 |
| --- | --- |
| ![RViz 中蓝车沿绿色路线绕开红色点云](results/detour.png) | ![横墙切断路径，右侧输出零速](results/blocked.png) |
| **新轨迹恢复跟踪** | **到达后归零** |
| ![重规划恢复后速度非零](results/resumed.png) | ![到达后剩余约三厘米](results/arrived.png) |

```bash
bash run.sh bench
bash run.sh bench --edge
```

两次都应出现 `PASS BENCH` 和 `final=(0,0)`。第一项以模拟接收端实际收到的速度回算里程计，验证封路停车和恢复。第二项复现车心可走、车角被挡的情况。测试在独立 ROS 域内模拟按键和接收端，不启动自瞄，不访问 USB。真实底盘的动力学、打滑、串口和下位机均未纳入测试。

| 其他测试 | 命令 |
| --- | --- |
| 以实车限速仿真前进半米 | `bash run.sh sim --slow --clear --goal 0.5 0` |
| 以实车限速跑 5 米动态场景 | `bash run.sh sim --slow` |
| 空场向左 2 米 | `bash run.sh sim --clear --goal 0 2` |
| 全部自检与 10 组无界面复测，约数分钟 | `bash run.sh verify` |

`verify` 会在 `~/rmul_dynamic_build/verify-*/` 下新建本轮日志、逐帧 CSV 和 `summary.csv`。单次仿真可加 `--headless` 自动结束，或加 `--trace /tmp/run01.csv` 导出新文件。每次换新文件名。

## 3　只看真实雷达，先不发速度

关闭旧导航、手动启动的雷达驱动和建图进程，避免重复占用端口。保持车静止。**这一步不用开自瞄。**

```bash
bash run.sh observe --goal 0.5 0
```

- `--goal X Y` 的单位是米。以本次静止初始化时的车头为基准，X 正方向朝前、Y 正方向朝左。`0 2` 为左移 2 米，`2 0` 为前进 2 米。省略目标会默认前进 **5 米**。雷达高度默认 **0.34 米**，无需输入。不加载 PCD，不在 RViz 点目标。
- 先等 `WAIT ORIGIN` 锁定静止起点，再等地图、规划和 MPC 就绪。`COUNTDOWN` 连续通过 2 秒才显示 `START READY`。观察模式始终显示 `NO OUTPUT`。上方 `TRACK` 只说明控制器在跟踪，右侧 `NAV OUT` 才表示导航输出。
- 白色为车心候选区域，灰蓝色为障碍余量，深色为未知或阻挡格。红色为显示的障碍回波，蓝色为车体，黄色为最终目标，粉色为临时目标。橙线为 A*，绿色为规划轨迹，蓝线为已走轨迹。紫红小格和橙框可定位车身受阻处。
- 若出现 `SIDE STEP`，小车计划先横移至粉色点，单次侧向目标距当前位置 0.40 米。确认**两侧和前方**都有余量，并核对第一段路线。保持 `READY` 后按 `Ctrl+C` 退出观察。

![启动面板上的倒计时，MPC 已有输入，实际输出仍为零](results/countdown.png)

## 4　核对通信，再进行受控试车

**先在断开驱动动力的台架上验收。** 断开发射机构，电控同学核对方向、单位、档位、独立硬件急停及遥控接管。分别验证导航数据中断而自瞄仍在线、USB 断开时下位机都能独立把速度清零。任何一项未确认都不要落地使能。单靠导航退出时发零无法覆盖电脑掉电、串口断开和下游保留旧速度。

1. 由自瞄同学启动已验证的 `action`，让它独占 STM32 串口。不要另开旧版 USB 直连导航。在与自瞄相同 ROS 环境的新终端进入本目录，运行只读检查。

```bash
bash run.sh link
```

启动转发前，应有一个 `nav_subscriber`，没有速度发布者。若自瞄域不同，按它的**实际设置**指定 `AUTOAIM_DOMAIN_ID` 和 `AUTOAIM_LOCALHOST_ONLY`。脚本默认沿用进入终端时的 ROS 域和本机限制，不必手动改成 94。

2. 固定架空车体、清空轮边。确认台架保护措施后，在**导航终端**启动短距离测试。

```bash
bash run.sh drive --goal 0.5 0
```

3. 输入 `CHECK` 并回车，开始零速通信。等起点锁定。另一个终端运行 `bash run.sh link`，应看到 `fixed_goal_velocity_relay`、`nav_subscriber` 和零速。提前输入 `ARM` 会被拒绝，不会排队。
4. 只有现场确认允许轮子运动且出现 `START READY` 后，在导航终端手动输入 `ARM` 并回车。可能立即运动。**架空只核对转向和停机，短时间内按回车退出，不要等它到达。** 架空时里程计可能一直没有平移。
5. 台架通过后，在平整、封闭、无人且有侧向余量的空场重新观察，再重复短距离流程。目标按每次启动的位置重新计算。到达后退出。紧急时先用硬件急停，正常结束时在导航终端按回车。用软质障碍测试，禁止真人挡车。

**通道恢复可能自动起步。** 已使能时，暂时无路会保持零速等待。一旦可行轨迹和控制重新有效，可能继续行驶。需要接近车体时先急停并解除动力。传感器超时、控制超时、定位跳变等故障会退出，排查后需重新启动确认。

## 5　车没动时看哪里

| 现象 | 优先检查 |
| --- | --- |
| `WAIT ORIGIN` / `WAIT SCAN` | 车体和雷达静止。看 `START` 中文提示及面板的 ODOM、FILTER、SCAN。安装位置或雷达跟车体相对转动会影响定位。 |
| `CHECK START` | 锁定后是否搬过车，定位是否漂移。看偏移厘米数和角度。重新放稳再启动。 |
| `WAIT CLEARANCE` / `WALL` | 查 `GUARD` 和最近阻挡格。若车体当前已覆盖未知区或有近距回波，移至开阔位置重新观察。白色终点不能保证车身能通过。 |
| `OBSTACLE` / `STOP / WAIT PATH` | 查看当前车身和通道。全封路时等待新路线。原有绿线可能包含走过的部分。 |
| `WAIT NEW PATH` / `WAIT MPC` / `ZERO CMD` | 换路短暂等待属预期。若持续，检查两包是否重新编译、控制节点日志和传感器刷新率。 |
| `MPC IN` 有速度但 `NAV OUT` 为零 | 确认正在运行 `drive`，已通过倒计时并手动使能。观察模式和未使能阶段始终输出零。 |
| `link` 显示非零，车仍不动 | ROS 看到了速度。请让同学在台架上继续查自瞄接收日志、串口帧、电控档位和电机反馈。不要增大速度强行尝试。 |

在本目录查看最近一次实机子进程日志和传感器频率。频率命令用 `Ctrl+C` 结束。

```bash
tail -n 60 ~/rmul-dynamic-94.log
source /opt/ros/humble/setup.bash
source ~/rmul_nav_2027_build/install/local_setup.bash
ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 ros2 topic hz /livox/lidar
ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 ros2 topic hz /Odometry
```

导航域为 94，模拟接收端为 95，窄通道规划测试为 96，图形仿真为 97，无界面仿真为 98。`/trial/mpc` 是内部指令。`/target_pos` 仅由实车转发进程发布，类型为 `std_msgs/msg/Int16MultiArray`，两项依次为前向、右向速度，单位 mm/s。真实安装方向须由电控核实。

本版本依赖雷达刚性安装、车身参考点和轴向正确。不能保证识别玻璃、坑洞及过低障碍。局部地图支持反复重规划，不能保证走出需要大幅后退的死胡同。
