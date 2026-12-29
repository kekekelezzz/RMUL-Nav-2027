# 无图动态避障 · 向左 2 米

**默认目标是启动时车头朝向的左侧 2 米。** 车放稳后自动锁定原点。导航用 MID-360 实时点云与 Point-LIO 里程计更新局部栅格，不读 PCD，不需要在 RViz 上选点。默认雷达高度 0.34 米。

遇到别的车时，有已观测的通道就尝试绕行，通道封死就停车。重新放行需要可行的新轨迹和对应速度。目标暂时被占时保留原目标，等待腾空。**整条路有可能先向前或向后绕。** 不能只清空车左侧的一条直线。

此前版本的记录见 [启动故障复现](results/left2/startup.txt) · [仿真结果](results/left2/summary.csv) · [转发与停车验证](results/left2/verification.txt)。复测本次起步改动用第 2 节的 `bench --start-case` 命令。

### 起点、终点和盲区如何处理

- 10 厘米栅格的地图内部默认可参与 A* 搜索。未扫到的格子单独记录，不给盲区加膨胀。实测障碍仍占格并按 9×9 膨胀，地图边界保留。当障碍截断直线时，绕行需要扫描范围支持，不能从墙后大片未观测区抄近路。
- 起点或终点落在膨胀边缘时，只在本帧规划副本的端点附近尝试减掉外圈。保留真实障碍、598 毫米车身按朝向投影后的空间及每侧 4 厘米余量。车身转斜或端点偏向障碍时可能没有可减的余量。车驶离起点后恢复普通膨胀，终点被占时仍等待。
- 若起点需要脱离膨胀区，按从近到远的顺序搜索最多 5 圈，每个轴最多偏移 5 格。先检查实际起点到候选格的车身通道，再让规划器生成驶向粉色出口的短轨迹。看到 `EXIT` 时里程计原点和黄色最终目标都不变。
- 原始回波决定雷达实际看到哪里。即使稠密点云滤掉 0.50 米内的点，近处真实障碍仍参与停车检查。障碍至少保留 0.48 秒，须有两帧扫清才撤销。单纯失去回波不会清空旧障碍。
- 静止车身下方缺测不再单独拦住起步。即将进入的区域仍须被观测。直行受阻可能先沿已确认的短路径换视角。若新方向仍被遮挡，车会以零速等待。即使 RViz 出现绿线也可能显示 `WALL`。

## 1　确认测试版本

在小电脑上先退出旧导航和仿真，再进入仓库。以下命令按此前小电脑的安装路径编写。先确认首行显示 `main` 分支且下方没有本地修改。若有修改，请先备份，拉取遇到冲突时保留现场，别用强制重置。

```bash
cd ~/YH_Sentry_nav_2026/RMUL2027/RMUL-Nav-2027
git status -sb
```

确认后依次执行。**本次改动包含 C++ 规划器，第一次更新后需要重新编译。** 新版在 `RMUL_DynamicNav` 目录。旧版 `RMUL_FixedGoal_relay` 和原比赛工程不包含此次更新。

```bash
git pull --ff-only origin main
git log -1 --oneline
cd RMUL_DynamicNav
bash run.sh build && bash run.sh check
```

看到 `2 packages finished`、单元测试 `OK` 和最后一行 `PASS forward5 left cross` 再继续。首次排查贴墙起步，先执行 `bash run.sh bench --start-case start`。应看到 `EXIT`、`PASS BENCH`、`exit=True` 和 `final=(0,0)`。这些测试不连接实车，也不需要启动自瞄。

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

## 2　先做软件测试

在 `RMUL_DynamicNav` 目录运行。**仿真和观察都不用启动自瞄。** 以下命令每次只运行一条，图形仿真到达后按 `Ctrl+C` 或关闭 RViz。

```bash
bash run.sh sim --slow
```

默认模拟一台 60 厘米宽的车横向驶入原路线并停住。蓝色车体应从侧面绕过，最后停在黄色目标附近。`--slow` 把上限设为与实车相同的 0.12 m/s。去掉它是 0.48 m/s 的快速仿真。横穿车辆的运动速度不随测试车限速改变。

若黄色目标暂时被遮住，观察[粉色临时目标](results/left2/flank.png)。车绕到侧边看清终点后，规划器会重新尝试到达原目标。

| 绕开仍停在路上的车 | 整条路被封，速度归零 |
| --- | --- |
| ![RViz 中车体正在绕行](results/left2/detour.png) | ![封路停车等待](results/left2/blocked.png) |
| **重新生成轨迹后恢复** | **绕过障碍到达左侧 2 米** |
| ![重新跟踪](results/left2/resumed.png) | ![到达时输出为零](results/left2/arrived.png) |

| 想验证的情况 | 命令 |
| --- | --- |
| 空场直达 | `bash run.sh sim --slow --clear` |
| 出发时中途已有一辆车 | `bash run.sh sim --slow --scene standing` |
| 另一辆车横穿后驶离 | `bash run.sh sim --slow --scene pass` |
| 全宽封路，再开放 | `bash run.sh sim --slow --scene blocked` |
| 终点暂时被占，再腾空 | `bash run.sh sim --slow --scene release` |
| 实车代码接模拟底盘 | `bash run.sh bench --left` |
| 模拟约 6% 漏点和坐标扰动 | `bash run.sh bench --left --noise` |
| 起点右侧距车心 0.40 米有墙，先脱离膨胀区 | `bash run.sh bench --start-case start` |
| 目标点距墙 0.40 米 | `bash run.sh bench --start-case goal` |
| 起点和终点沿同一面墙 | `bash run.sh bench --start-case parallel` |
| 单个 30° 盲区，左侧通道可见 | `bash run.sh bench --start-case one30` |
| 三处 18° 遮挡，停车后让模拟遮挡方向往复变化 20° | `bash run.sh bench --start-case three18 --sweep 20` |
| 三处 30° 遮挡，停车后让模拟遮挡方向往复变化 40° | `bash run.sh bench --start-case three30 --sweep 40` |
| 一次运行左移验收与回归检查 | `bash run.sh verify-left` |

`bench` 使用模拟雷达、里程计、键盘及独立 ROS 话题，按模拟接收端实际收到的速度积分，检查方向、限速、到达和最后连续零速。完整到达应出现 `PASS BENCH` 和 `final=(0,0)`。**这不能证明自瞄串口、电控、轮子和实际制动正常。**

三处遮挡用模拟角度 0°、120°、−120°。`--sweep` 只改变测试点云，在侧移遇阻停车 1 秒后让遮挡方向在 0° 到指定角度之间往复变化，不控制任何实物。每次只运行一个 `bench`，避免模拟里程计相互干扰。

本轮模拟中，每处宽 18°、方向变化 20° 时恢复行驶并到达。每处宽 30° 时，将同一测试的 `--sweep 40` 改为 `--sweep 20` 会留下未观测格，车停在 `WALL`，到达测试超时。增加至 40° 后恢复。删去整个 `--sweep 40` 可复现持续固定遮挡。角度是模拟条件，不能据此确定实车支柱需要转动多少度。

`verify-left` 把日志、逐帧 CSV 和汇总表放在 `~/rmul_dynamic_build/left-check-*/`。单次仿真可加 `--headless` 自动结束，或加 `--trace /tmp/run01.csv` 导出新文件。每次换新文件名。保留旧版 `bash run.sh verify` 和 `bash run.sh sim --goal 5 0` 供回归对比。

## 3　只看真实雷达，先不发速度

关闭旧导航、手动启动的雷达驱动和建图进程，避免重复占用端口。保持车静止。**这一步不用开自瞄。**

```bash
bash run.sh observe
```

- `--goal X Y` 的单位是米。以本次静止初始化时的车头为基准，X 正方向朝前、Y 正方向朝左。`0 2` 为左移 2 米，`2 0` 为前进 2 米。省略目标会默认向左 **2 米**。雷达高度默认 **0.34 米**，无需输入。不加载 PCD，不在 RViz 点目标。
- 先等 `WAIT ORIGIN` 锁定静止起点，再等地图、规划和 MPC 就绪。`COUNTDOWN` 连续通过 2 秒才显示 `START READY`。观察模式始终显示 `NO OUTPUT`。上方 `TRACK` 只说明控制器在跟踪，右侧 `NAV OUT` 才表示导航输出。
- 白色为已观测可选区域，浅蓝色为可搜索的未知格，灰蓝色为障碍余量或绕行限制，深色为阻挡格。红色为显示的障碍回波，蓝色为车体，黄色为最终目标，粉色为临时目标。橙线为 A*，绿色为规划轨迹，蓝线为已走轨迹。紫红小格和橙框可定位车身受阻处。
- 若出现 `SIDE STEP`，小车计划先横移至粉色点，单次侧向目标距当前位置 0.40 米。确认**两侧和前方**都有余量，并核对第一段路线。保持 `READY` 后按 `Ctrl+C` 退出观察。

**静止时可以先检查建图与重规划。** 在已断开驱动动力的情况下，把雷达能扫到的软箱放在左移路线中段。红点应出现在蓝车与黄点之间。若旁边有足够已观测空间，查看绿线是否绕开箱子，或先指向粉色临时点。封死通道应等待。移走箱子后再看是否恢复直达路线。全程确认 `NO OUTPUT`，结束后按 `Ctrl+C`。车没动时，因遮挡看不到终点的情况可能要等视角发生变化才会更新。

## 4　核对通信，再进行受控试车

**先在断开驱动动力的台架上验收。** 断开发射机构，电控同学核对方向、单位、档位、独立硬件急停及遥控接管。分别验证导航数据中断而自瞄仍在线、USB 断开时下位机都能独立把速度清零。任何一项未确认都不要落地使能。单靠导航退出时发零无法覆盖电脑掉电、串口断开和下游保留旧速度。

1. 由自瞄同学启动已验证的 `action`，让它独占 STM32 串口。不要另开旧版 USB 直连导航。在与自瞄相同 ROS 环境的新终端进入本目录，运行只读检查。

```bash
bash run.sh link
```

启动转发前，应有一个 `nav_subscriber`，没有速度发布者。若自瞄域不同，按它的**实际设置**指定 `AUTOAIM_DOMAIN_ID` 和 `AUTOAIM_LOCALHOST_ONLY`。脚本默认沿用进入终端时的 ROS 域和本机限制，不必手动改成 94。

2. 固定架空车体、清空轮边。确认台架保护措施后，在**导航终端**启动默认左移测试。另开一个终端用于第 3 步的只读检查，先在那个终端进入相同目录。

```bash
cd ~/YH_Sentry_nav_2026/RMUL2027/RMUL-Nav-2027/RMUL_DynamicNav
```

回到**导航终端**执行下方命令。

```bash
bash run.sh drive
```

3. 输入 `CHECK` 并回车，开始零速通信。等起点锁定。另一个终端运行 `bash run.sh link`，应看到 `fixed_goal_velocity_relay`、`nav_subscriber` 和零速。提前输入 `ARM` 会被拒绝，不会排队。
4. 只有现场确认允许轮子运动且出现 `START READY` 后，在导航终端手动输入 `ARM` 并回车。可能立即运动。**架空只核对转向和停机，短时间内按回车退出，不要等它到达。** 架空时里程计可能一直没有平移。
5. 台架通过后，在平整、封闭、无人且有侧向余量的空场重新观察，先验证左移方向与停车，再放入软质障碍复测。目标按每次启动的位置重新计算。到达后退出。紧急时先用硬件急停，正常结束时在导航终端按回车。禁止真人挡车。

**通道恢复可能自动起步。** 已使能时，暂时无路会保持零速等待。一旦可行轨迹和控制重新有效，可能继续行驶。需要接近车体时先急停并解除动力。传感器超时、控制超时、定位跳变等故障会退出，排查后需重新启动确认。

## 5　车没动时看哪里

| 现象 | 优先检查 |
| --- | --- |
| `WAIT ORIGIN` / `WAIT SCAN` | 车体和雷达静止。看 `START` 中文提示及面板的 ODOM、FILTER、SCAN。安装位置或雷达跟车体相对转动会影响定位。 |
| `CHECK START` | 锁定后是否搬过车，定位是否漂移。看偏移厘米数和角度。重新放稳再启动。 |
| `WAIT CLEARANCE` / `WALL` | 查 `GUARD` 和最近阻挡格。`HIT` 表示实测障碍，`UNKNOWN` 表示车身即将进入未确认区域。若起点没有可用出口，在底盘断开动力后换位置重新观察。 |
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
