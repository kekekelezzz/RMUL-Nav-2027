# RMUL-Nav-2027

Ubuntu 22.04 / ROS 2 Humble 导航源码与仿真记录。请分别构建各工程，同名 ROS 包不能在仓库根目录混合编译。

- [RMUL 导航与地图](RMUL_nav_2027/README.md)
- [独立导航实验](RMUL_FixedGoal/README.md) · [五米滚动规划](RMUL_FixedGoal/FORWARD5.md) · [现场建图](RMUL_FixedGoal/FIELD.md)
- [MID-360 点云对比](MID360_Compare/README.md)
- [Nav-2027 工程快照](Nav-2027/README.md)

## 仿真

安装各工程依赖后，在仓库根目录执行

```bash
(cd RMUL_nav_2027 && bash nav.sh all)
cd RMUL_FixedGoal
bash run.sh build
bash run.sh forward5 --sim
```

[仿真测试记录](RMUL_FixedGoal/results/)使用合成数据，实车联调尚未验证。
