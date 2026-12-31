#include "PathPlanningNode.h"
#include <Eigen/Dense>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <limits>
#include <cstdint>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "trajectory_msgs/msg/multi_dof_joint_trajectory.hpp"
#include <cmath>
#include <tf2/LinearMath/Quaternion.hpp>  // 添加用于创建四元数的头文件
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>  // 添加tf2转换头文件

#include <algorithm>
#include <rclcpp/parameter_map.hpp>
#include <chrono>
#include <queue>
#include <std_msgs/msg/header.hpp>
#include <vector>

namespace {
// 用多边形顶点判断点是否在凸多边形内（与顶点绕向无关，不依赖 A/b 半平面符号约定）
bool pointInConvexPolygon(const std::vector<Eigen::Vector2d>& poly,
                          const Eigen::Vector2d& p,
                          double eps = 1e-6)
{
    if (poly.size() < 3) {
        return false;
    }
    double sign = 0.0;
    for (size_t i = 0; i < poly.size(); ++i) {
        const Eigen::Vector2d& a = poly[i];
        const Eigen::Vector2d& b = poly[(i + 1) % poly.size()];
        const double cross = (b.x() - a.x()) * (p.y() - a.y())
                           - (b.y() - a.y()) * (p.x() - a.x());
        if (std::abs(cross) < eps) {
            continue;
        }
        if (sign == 0.0) {
            sign = cross;
        } else if (sign * cross < 0.0) {
            return false;
        }
    }
    return true;
}

// 与 MPC、转发器共用 go_go_go 的 max_lin_speed，配置单位为 m/s。
double readMaxSpeed() {
    const auto file = ament_index_cpp::get_package_share_directory("go_go_go")
                    + "/config/go_go_go.params.yaml";
    const auto params = rclcpp::parameter_map_from_yaml_file(file);
    for (const auto& param : params.at("/go_go_go_node")) {
        if (param.get_name() == "max_lin_speed") {
            const double value = param.as_double();
            if (std::isfinite(value) && value > 0 && value <= 32.767) return value;
        }
    }
    throw std::runtime_error("Invalid max_lin_speed in " + file);
}

// 本文件的 main 只启动一个节点，所有回调由单线程执行器串行调用。
struct ReplanState {
    // 独立测试动态重规划，不接收比赛决策。原始里程计与 YH 搜索出的起点分别保存。
    nav_msgs::msg::Odometry::SharedPtr odom;
    std::chrono::steady_clock::time_point lastOdom;
    double maxVelGrid = 0.;
    Eigen::Vector2d actual = Eigen::Vector2d::Zero();
    rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr scan_ready;
    MapNode goal;
    bool active = false;
    std::vector<TrajOpt::Sample> trajectory;
    size_t progress = 0;
    std::vector<unsigned char> blocked;
    int height = 0;
    std::vector<int> base;
    std::vector<unsigned char> failedMap;
    MapNode failedStart;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr debug;
    visualization_msgs::msg::MarkerArray markers;

    void mark(int id, const std::vector<Eigen::Vector2d>& points, double scale) {
        visualization_msgs::msg::Marker m;
        m.header.frame_id = "map";
        m.ns = id == 0 ? "AStar" : id == 1 ? "Candidate" : "Collision";
        m.id = id;
        m.type = id == 2 ? m.SPHERE_LIST : m.LINE_STRIP;
        m.action = points.empty() ? m.DELETE : m.ADD;
        m.pose.orientation.w = 1;
        m.scale.x = m.scale.y = m.scale.z = id == 2 ? .24 : .035;
        m.color.a = .95;
        m.color.r = id == 0 ? 0.f : 1.f;
        m.color.g = id == 2 ? 0.f : .65f;
        m.color.b = id == 0 ? 1.f : 0.f;
        for (const auto& v : points) {
            geometry_msgs::msg::Point p;
            p.x = v.x()/scale;
            p.y = v.y()/scale;
            p.z = id == 2 ? .25 : .04 + .02*id;
            m.points.push_back(p);
        }
        markers.markers.push_back(m);
    }

    // 独立记录本帧动态障碍的方形膨胀区，避免静态地图反复触发重规划。
    void update(const std::vector<int>& obstacles, int width, int rows, int radius) {
        height = rows;
        blocked.assign(static_cast<size_t>(width) * static_cast<size_t>(rows), 0);
        for (size_t i = 0; i + 1 < obstacles.size(); i += 2) {
            int x = obstacles[i], y = obstacles[i + 1];
            if (blocked[index(x, y)] == 2) continue;
            for (int a = std::max(0, x - radius); a <= std::min(width - 1, x + radius); ++a)
                for (int b = std::max(0, y - radius); b <= std::min(rows - 1, y + radius); ++b)
                    if (!blocked[index(a, b)]) blocked[index(a, b)] = 1;
            blocked[index(x, y)] = 2;
        }
    }

    size_t index(int x, int y) const {
        return static_cast<size_t>(x) * static_cast<size_t>(height) + static_cast<size_t>(y);
    }

    // 四邻域路径不穿过斜对角障碍的公共顶点。
    std::vector<Eigen::Vector2d> fallback(const GridMap& map, int sx, int sy, int gx, int gy) {
        const int rows = map.getSizeY();
        const int first = sx*rows+sy, last = gx*rows+gy;
        std::vector<int> parent(static_cast<size_t>(map.getSizeX()*rows), -1);
        std::queue<int> pending;
        pending.push(first);
        parent[first] = first;
        while (!pending.empty() && parent[last] < 0) {
            const int id = pending.front();
            pending.pop();
            for (int offset : {rows, -rows, 1, -1}) {
                const int next = id + offset;
                if (next < 0 || next >= int(parent.size()) || parent[next] >= 0 ||
                    std::abs(next%rows-id%rows)>1 || map.getGridCellValue(next/rows,next%rows)) continue;
                parent[next] = id;
                pending.push(next);
            }
        }
        std::vector<Eigen::Vector2d> centers;
        if (parent[last] < 0) return centers;
        for (int i=last; i!=first; i=parent[i])
            centers.emplace_back(i/rows+.5, i%rows+.5);
        centers.emplace_back(sx+.5, sy+.5);
        centers.emplace_back(sx,sy);
        std::reverse(centers.begin(), centers.end());
        return centers;
    }

    // 按穿过栅格边界的顺序检查整段，包含两端。
    bool intersects(const Eigen::Vector2d& a, const Eigen::Vector2d& b,
                    const GridMap& map, Eigen::Vector2d* hit = nullptr) const {
        int x = static_cast<int>(std::floor(a.x())), y = static_cast<int>(std::floor(a.y()));
        const int end_x = static_cast<int>(std::floor(b.x())), end_y = static_cast<int>(std::floor(b.y()));
        const int sx = end_x > x ? 1 : -1, sy = end_y > y ? 1 : -1;
        const double dx = std::abs(b.x() - a.x()), dy = std::abs(b.y() - a.y());
        double tx = std::abs(x + (sx > 0) - a.x()), ty = std::abs(y + (sy > 0) - a.y());
        while (true) {
            if (!map.isWithinBounds(x,y) || map.getGridCellValue(x,y)) {
                if (hit) *hit = Eigen::Vector2d(x+.5,y+.5);
                return true;
            }
            if (x == end_x && y == end_y) return false;
            if (y == end_y || (x != end_x && tx * dy < ty * dx)) {
                x += sx;
                tx += 1.0;
            } else if (x == end_x || ty * dx < tx * dy) {
                y += sy;
                ty += 1.0;
            } else {
                if (map.getGridCellValue(x+sx,y) || map.getGridCellValue(x,y+sy)) {
                    if (hit) *hit = map.getGridCellValue(x+sx,y) ?
                        Eigen::Vector2d(x+sx+.5,y+.5) : Eigen::Vector2d(x+.5,y+sy+.5);
                    return true;
                }
                x += sx;
                y += sy;
                tx += 1.0;
                ty += 1.0;
            }
        }
    }

    bool needsPlan(const MapNode& current, const GridMap& map) {
        const Eigen::Vector2d& position = actual;
        if ((position-Eigen::Vector2d(goal.x,goal.y)).norm() < 1.5) {
            active = false;
            return false;
        }
        if (trajectory.empty())
            return current.x != failedStart.x || current.y != failedStart.y || blocked != failedMap;
        double best = std::numeric_limits<double>::infinity();
        for (size_t i = progress; i < trajectory.size(); ++i) {
            const double distance = (trajectory[i].pos - position).squaredNorm();
            if (distance < best) {
                best = distance;
                progress = i;
            }
        }
        Eigen::Vector2d previous = actual;
        for (size_t i = progress; i < trajectory.size(); ++i) {
            if (intersects(previous, trajectory[i].pos, map)) return true;
            previous = trajectory[i].pos;
        }
        return false;
    }
};
ReplanState replan;

// 与 YH 一样仅临时清除起终点附近的膨胀格。检查剩余轨迹时也用同一份地图，
// 不再用 try2 未放宽的 blocked 重复否决。实际命中格始终保留。
struct EndpointView {
    GridMap& map;
    std::vector<std::tuple<int,int,int>> saved;
    EndpointView(GridMap& grid, const MapNode& start, const MapNode& goal, int radius)
        : map(grid) {
        map.saveAreaState(start.x,start.y,radius,saved);
        std::vector<std::tuple<int,int,int>> end;
        map.saveAreaState(goal.x,goal.y,radius,end);
        saved.insert(saved.end(),end.begin(),end.end());
        map.clearInflatedAreaOnly(start.x,start.y,radius);
        map.clearInflatedAreaOnly(goal.x,goal.y,radius);
    }
    ~EndpointView() { map.restoreAreaState(saved); }
};
}  // namespace

PathPlanningNode::PathPlanningNode() : Node("path_planning_node") {
    this->declare_parameter<double>("odom_to_map_x");
    this->declare_parameter<double>("odom_to_map_y");
    this->declare_parameter<double>("odom_to_map_yaw");
    this->declare_parameter<double>("maptransform_x");
    this->declare_parameter<double>("maptransform_y");
    this->declare_parameter<double>("global_z_min");
    this->declare_parameter<double>("global_z_max");
    this->declare_parameter<double>("local_z_min");
    this->declare_parameter<double>("local_z_max");
    this->declare_parameter<int>("grid_radius");
    this->declare_parameter<int>("map_size_x");
    this->declare_parameter<int>("map_size_y");
    this->declare_parameter<bool>("enable_load_global_map_from_pcd");  // 默认为false

    this->get_parameter("odom_to_map_x", odom_to_map_x);
    this->get_parameter("odom_to_map_y", odom_to_map_y);
    this->get_parameter("odom_to_map_yaw", odom_to_map_yaw);
    this->get_parameter("maptransform_x", maptransform_x_);
    this->get_parameter("maptransform_y", maptransform_y_);
    this->get_parameter("global_z_min", global_z_min);
    this->get_parameter("global_z_max", global_z_max);
    this->get_parameter("local_z_min", local_z_min);
    this->get_parameter("local_z_max", local_z_max);
    this->get_parameter("grid_radius", grid_radius_);
    this->get_parameter("map_size_x", map_size_x_);
    this->get_parameter("map_size_y", map_size_y_);
    this->get_parameter("enable_load_global_map_from_pcd", enable_load_global_map_from_pcd);

    replan.maxVelGrid = readMaxSpeed() * resolution;
    RCLCPP_INFO(get_logger(), "MINCO speed limit %.3f m/s = %.3f cells/s",
                replan.maxVelGrid / resolution, replan.maxVelGrid);

    // 初始化TF2相关
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    
    // 在节点启动时读取static_odom_to_map变换
    initializeOdomToMapTransform();

    replan.debug = create_publisher<visualization_msgs::msg::MarkerArray>(
        "/replan_debug", rclcpp::QoS(1).transient_local());
    replan.scan_ready = create_publisher<std_msgs::msg::Header>("/come_on1/scan_ready", 1);
    // 订阅Odometry话题
    odometry_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/Odometry", 10,
        std::bind(&PathPlanningNode::odometryCallback, this, std::placeholders::_1));
    
    // 订阅PointCloud2话题
    pointcloud_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/cloud_registered", 10,
        std::bind(&PathPlanningNode::pointcloudCallback, this, std::placeholders::_1));
    
    // 订阅rviz2的2D Goal话题
    goal_subscriber_ = this->create_subscription<geometry_msgs::msg::PoseStamped>( "/come_on1/goal", 10,
        std::bind(&PathPlanningNode::goalCallback, this, std::placeholders::_1));
    
    // 发布路径话题
    path_publisher_ = this->create_publisher<nav_msgs::msg::Path>("/planned_path", 10);
 
    // 发布栅格地图话题
    map_publisher_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/obstacle_grid_map", 10);

    // 创建安全走廊可视化发布器
    corridor_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/safe_corridors", 10);

    // 创建栅格单元可视化发布器（每个占用格显示为一个小立方体）
    grid_cells_publisher_ = this->create_publisher<visualization_msgs::msg::Marker>("/grid_cells", 10);

    // 轨迹（带速度）发布器
    traj_publisher_ = this->create_publisher<trajectory_msgs::msg::MultiDOFJointTrajectory>("/planned_trajectory", 10);

    // 轨迹速度可视化发布器（用于RViz显示速度向量）
    trajvel_visual_publisher_ = this->create_publisher<visualization_msgs::msg::Marker>("/trajectory_vel", 10);
    
    // 初始化地图（根据实际需求调整大小）
    grid_map_ = std::make_shared<GridMap>(map_size_x_, map_size_y_, grid_radius_);

    // 如果还没有接收到里程计，默认将起点设置为odom设定原点
    current_position_.x = odom_to_map_x * resolution;
    current_position_.y = odom_to_map_y * resolution;
    
    // 初始化A*算法
    astar_ = std::make_unique<AStar>(*grid_map_);
    
    // 初始化安全走廊生成器
    corridor_generator_ = std::make_unique<SafeTravelCorridor2D>(grid_map_);

    // 初始化轨迹优化器
    trajopt = std::make_unique<TrajOpt>();

    // 设置地图发布定时器（2Hz频率）
    map_publish_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(10),
        std::bind(&PathPlanningNode::mapPublishTimerCallback, this));
    
    // 根据参数决定是否从PCD文件加载全局地图
    if (enable_load_global_map_from_pcd) {
        loadGlobalMapFromPCD();
        RCLCPP_INFO(this->get_logger(), "Loaded global map from PCD file");
    } else {
        RCLCPP_INFO(this->get_logger(), "Skipped loading global map from PCD file based on parameter setting");
    }

    RCLCPP_INFO(this->get_logger(), "PathPlanningNode initialized successfully");
}


// 在节点启动时读取static_odom_to_map变换
void PathPlanningNode::initializeOdomToMapTransform() {
    try {
        // 等待TF变换可用，最多等待5秒
        geometry_msgs::msg::TransformStamped odom_to_map_transform = 
            tf_buffer_->lookupTransform("map", "odom", tf2::TimePointZero, tf2::durationFromSec(5.0));
        
        // 提取平移和旋转信息（odom坐标系原点在map坐标系中的坐标）
        odom_to_map_x = odom_to_map_transform.transform.translation.x;
        odom_to_map_y = odom_to_map_transform.transform.translation.y;
        
        // 将四元数转换为欧拉角获取yaw
        tf2::Quaternion quat;
        tf2::fromMsg(odom_to_map_transform.transform.rotation, quat);
        tf2::Matrix3x3 mat(quat);
        double roll, pitch, yaw;
        mat.getRPY(roll, pitch, yaw);
        odom_to_map_yaw = yaw;
        
        RCLCPP_INFO(this->get_logger(), 
                   "Successfully initialized odom->map transform: x=%f, y=%f, yaw=%f", 
                   odom_to_map_x, odom_to_map_y, odom_to_map_yaw);
        
    } catch (tf2::TransformException &ex) {
        RCLCPP_ERROR(this->get_logger(), 
                    "Failed to lookup transform from odom to map: %s", ex.what());
        RCLCPP_WARN(this->get_logger(), 
                   "Using default values");
        
        // 使用参数文件中的默认值
        RCLCPP_WARN(this->get_logger(),
                "Keeping configured odom->map defaults: x=%f, y=%f, yaw=%f",
                odom_to_map_x, odom_to_map_y, odom_to_map_yaw);
    }
}
// 设置起点（机器人自身位置）
void PathPlanningNode::odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    // 将odom坐标系下的位置转换到map坐标系
    double raw_x = msg->pose.pose.position.x + odom_to_map_x;
    double raw_y = msg->pose.pose.position.y + odom_to_map_y;
    
    if (!std::isfinite(raw_x) || !std::isfinite(raw_y)) return;
    replan.lastOdom = std::chrono::steady_clock::now();
    replan.odom = msg;
    replan.actual = Eigen::Vector2d(raw_x, raw_y) * resolution;
    refreshGridStart();
}

// 点云或目标更新只重选规划栅格，不能刷新旧里程计的到达时间。
void PathPlanningNode::refreshGridStart() {
    int grid_x = static_cast<int>(replan.actual.x());
    int grid_y = static_cast<int>(replan.actual.y());
    
    // 检查当前位置是否为障碍物（包括原始障碍物或膨胀障碍物）
    if (grid_map_->isWithinBounds(grid_x, grid_y) && 
        (grid_map_->isObstacle(grid_x, grid_y) || grid_map_->isInflatedObstacle(grid_x, grid_y))) {
        // 保留 YH 原版从内到外搜索五圈的起点处理。
        bool found_valid_point = false;
        int search_radius = 5;
        
        // 从内到外搜索非障碍物点
        for (int radius = 1; radius <= search_radius; ++radius) {
            for (int dx = -radius; dx <= radius; ++dx) {
                for (int dy = -radius; dy <= radius; ++dy) {
                    // 跳过内层已经搜索过的点
                    if (std::abs(dx) < radius && std::abs(dy) < radius) {
                        continue;
                    }
                    int candidate_x = grid_x + dx;
                    int candidate_y = grid_y + dy;
                    if (grid_map_->isWithinBounds(candidate_x, candidate_y) && 
                        !grid_map_->isObstacle(candidate_x, candidate_y) &&
                        !grid_map_->isInflatedObstacle(candidate_x, candidate_y)) {
                        // 找到非障碍物点，使用该点作为起点
                        current_position_.x = candidate_x;
                        current_position_.y = candidate_y;
                        found_valid_point = true;
                        // RCLCPP_INFO(this->get_logger(), "real start point at (%d, %d)", candidate_x, candidate_y);
                        break;
                    }
                }
                if (found_valid_point) break;
            }
            if (found_valid_point) break;
        }
        if (!found_valid_point) {
            current_position_.x = grid_x;
            current_position_.y = grid_y;
        }
    } else {
        // 当前位置不是障碍物，直接使用
        current_position_.x = grid_x;
        current_position_.y = grid_y;
    }
}
// 设置局部地图障碍物
void PathPlanningNode::pointcloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    if (!msg->width || !msg->height) return;
    // 检查是否是第一次接收到点云消息
    static auto last_update_time = this->now();
    auto current_time = this->now();
    
    // 如果距离上次更新不足0.5秒，则跳过这次更新
    if ((current_time - last_update_time).seconds() < 0.5) {
        return;
    }
    
    // 更新最后更新时间
    last_update_time = current_time;
    // 处理点云数据，更新障碍物地图
    std::vector<int> current_obstacles;
    auto now = this->now();

    // 解析点云数据
    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");
    
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
        if (!std::isfinite(*iter_x) || !std::isfinite(*iter_y)) continue;
        // 按原版配置过滤高度。
        if (*iter_z > local_z_min && *iter_z < local_z_max) {
            // 将odom坐标系下的点云坐标转换到map坐标系
            double map_x = *iter_x + odom_to_map_x;
            double map_y = *iter_y + odom_to_map_y;
            
            // 将坐标放大10倍并转换为栅格坐标
            int grid_x = static_cast<int>(map_x * resolution);
            int grid_y = static_cast<int>(map_y * resolution);
            
            // 检查坐标是否在地图范围内
            if (grid_map_->isWithinBounds(grid_x, grid_y)) {
                // 记录当前消息包设置的障碍物坐标
                current_obstacles.push_back(grid_x);
                current_obstacles.push_back(grid_y);
            }  
        }
    }
    // 每帧从静态底图叠加，移除动态点时保留重叠的静态膨胀区。
    int* data = grid_map_->getGridData();
    if (replan.base.empty())
        replan.base.assign(data, data + map_size_x_ * map_size_y_);
    std::vector<int> dynamic;
    for (size_t i = 0; i+1 < current_obstacles.size(); i += 2) {
        int x = current_obstacles[i], y = current_obstacles[i+1];
        if (replan.base[static_cast<size_t>(x*map_size_y_+y)] != 1) {
            dynamic.push_back(x);
            dynamic.push_back(y);
        }
    }
    replan.update(dynamic, map_size_x_, map_size_y_, grid_radius_);
    for (size_t i = 0; i < replan.base.size(); ++i)
        data[i] = replan.blocked[i] == 2 ? 1 :
                  replan.base[i] ? replan.base[i] : replan.blocked[i] ? 2 : 0;

    replan.scan_ready->publish(msg->header);
    if (!replan.active || !replan.odom) return;
    refreshGridStart();  // 在新地图上重新执行 YH 的五圈搜索
    {
        EndpointView view(*grid_map_, current_position_, replan.goal, grid_radius_);
        if (!replan.needsPlan(current_position_, *grid_map_)) return;
    }
    // 已失效的原轨迹不能在求解新轨迹时继续驱动车辆。
    if (!replan.trajectory.empty()) {
        trajectory_msgs::msg::MultiDOFJointTrajectory stop;
        stop.header.stamp = now;
        stop.header.frame_id = "map";
        traj_publisher_->publish(stop);
    }
    RCLCPP_INFO(get_logger(), "Replanning from current position after map update");
    planPath(current_position_, replan.goal);
}

// 设置目标
void PathPlanningNode::goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    if (!replan.odom || replan.base.empty() || msg->header.frame_id != "map") return;
    refreshGridStart();
    // 处理新的目标点（目标点已经在map坐标系下）
    MapNode goal(msg->pose.position.x * resolution, msg->pose.position.y * resolution);

    double goal_map_x = goal.x / resolution;
    double goal_map_y = goal.y / resolution;

    RCLCPP_INFO(this->get_logger(), "New goal received (grid): (%f, %f), (m): (%f, %f)", 
               goal.x, goal.y, goal_map_x, goal_map_y);

    RCLCPP_DEBUG(this->get_logger(), "Current start (grid): (%f, %f)", current_position_.x, current_position_.y);

    replan.goal = goal;
    replan.active = grid_map_->isWithinBounds(static_cast<int>(goal.x), static_cast<int>(goal.y));
    replan.trajectory.clear();
    replan.progress = 0;
    // 执行A*路径规划
    planPath(current_position_, goal);
}

// 规划路径，主要
void PathPlanningNode::planPath(const MapNode& start, const MapNode& goal) {
    // 诊断信息：打印起点/终点栅格坐标及对应是否为障碍或越界
    int sx = static_cast<int>(start.x);
    int sy = static_cast<int>(start.y);
    int gx = static_cast<int>(goal.x);
    int gy = static_cast<int>(goal.y);

    bool start_in_bounds = grid_map_->isWithinBounds(sx, sy);
    bool goal_in_bounds = grid_map_->isWithinBounds(gx, gy);
    bool start_is_obst = start_in_bounds ? grid_map_->isObstacle(sx, sy) : false;
    bool goal_is_obst = goal_in_bounds ? grid_map_->isObstacle(gx, gy) : false;
    bool start_is_inflated = start_in_bounds ? grid_map_->isInflatedObstacle(sx, sy) : false;
    bool goal_is_inflated = goal_in_bounds ? grid_map_->isInflatedObstacle(gx, gy) : false;

    RCLCPP_INFO(this->get_logger(), "Planning: start(grid)=(%d,%d) in_bounds=%d is_obstacle=%d is_inflated=%d; goal(grid)=(%d,%d) in_bounds=%d is_obstacle=%d is_inflated=%d",
               sx, sy, (int)start_in_bounds, (int)start_is_obst, (int)start_is_inflated,
               gx, gy, (int)goal_in_bounds, (int)goal_is_obst, (int)goal_is_inflated);

    if (!start_in_bounds || !goal_in_bounds) {
        RCLCPP_WARN(this->get_logger(), "Start or goal position out of map bounds");
        replan.active = false;
        replan.trajectory.clear();
        traj_publisher_->publish(trajectory_msgs::msg::MultiDOFJointTrajectory{});
        return;
    }

    if (start_is_obst || start_is_inflated) {
        RCLCPP_WARN(this->get_logger(), "Start position is inside an obstacle or inflated area (grid %d,%d)", sx, sy);
    }
    if (goal_is_obst || goal_is_inflated) {
        RCLCPP_WARN(this->get_logger(), "Goal position is inside an obstacle or inflated area (grid %d,%d)", gx, gy);
    }

    EndpointView view(*grid_map_, start, goal, grid_radius_);
    using Vec = Eigen::Vector2d;
    const Vec origin(start.x, start.y);
    std::vector<TrajOpt::Sample> traj;
    std::vector<Vec> raw, candidate, hits;
    auto validate = [&](const auto& samples) {
        // 替代起点只影响规划，不能跳过实车到替代起点之间的障碍物。
        if (replan.intersects(replan.actual, origin, *grid_map_)) return false;
        Vec previous = origin;
        for (const auto& sample : samples) {
            if (!sample.pos.allFinite() || !sample.vel.allFinite() || !std::isfinite(sample.t))
                return false;
            Vec hit;
            if (replan.intersects(previous, sample.pos, *grid_map_, &hit)) {
                hits.push_back(hit);
                const bool dynamic = grid_map_->isWithinBounds(int(hit.x()),int(hit.y())) &&
                    !replan.blocked.empty() && replan.blocked[replan.index(int(hit.x()), int(hit.y()))];
                RCLCPP_WARN(get_logger(), "Collision (%s) at (%.2f, %.2f) m",
                    dynamic ? "dynamic" : "static/bounds", hit.x()/resolution, hit.y()/resolution);
                return false;
            }
            previous = sample.pos;
        }
        return !samples.empty();
    };
    for (int extra : {0, 2}) {
        if (grid_map_->getGridCellValue(sx,sy) || grid_map_->getGridCellValue(gx,gy)) break;
        int* data = grid_map_->getGridData();
        std::vector<int> saved;
        if (extra) {
            if (std::find(replan.blocked.begin(), replan.blocked.end(), 2) == replan.blocked.end()) break;
            saved.assign(data, data + map_size_x_*map_size_y_);
            for (int x=0; x<map_size_x_; ++x)
                for (int y=0; y<map_size_y_; ++y)
                    if (!replan.blocked.empty() && replan.blocked[replan.index(x,y)] == 2)
                        grid_map_->setInflatedObstacle(x,y,grid_radius_+extra);
        }
        auto route = astar_->Search(start, goal);
        if (route.size() >= 2) {
            std::vector<Vec> path;
            for (const auto& p : astar_->extractKeyPoints(route, 5.0))
                path.emplace_back(p.x, p.y);
            // 原 A* 可在距目标不足两格时返回；轨迹终点仍使用实际指定的两米目标。
            if (!path.empty()) path.back() = Vec(goal.x, goal.y);
            auto corridors = corridor_generator_->buildCorridor(path,32,10);
            publishCorridors(corridors);
            // 两次 MINCO 求解都按各自的首段走廊检查起点。失效轨迹仍先停车。
            const bool fresh = std::chrono::steady_clock::now() - replan.lastOdom
                               < std::chrono::milliseconds(200);
            Vec initPos = origin, initVel = Vec::Zero();
            bool inherit = false;
            if (fresh && !corridors.empty()) {
                const auto& first = corridors.front();
                const bool inside = first.vertices.empty()
                    ? first.contains(replan.actual)
                    : pointInConvexPolygon(first.vertices, replan.actual);
                const auto& v = replan.odom->twist.twist.linear;
                if (inside && std::isfinite(v.x) && std::isfinite(v.y)) {
                    initPos = replan.actual;
                    initVel = Eigen::Rotation2Dd(odom_to_map_yaw) * Vec(v.x,v.y) * resolution;
                    inherit = true;
                }
            }
            RCLCPP_INFO(get_logger(), "MINCO start: fresh=%d inherit=%d pos=(%.3f,%.3f) m speed=%.3f m/s",
                        int(fresh), int(inherit), initPos.x()/resolution, initPos.y()/resolution,
                        std::min(initVel.norm(),replan.maxVelGrid)/resolution);
            traj = trajopt->Planning(path, corridors, initPos, initVel, replan.maxVelGrid);
        }
        if (extra) std::copy(saved.begin(), saved.end(), data);
        if (route.size() < 2) break;
        if (!extra) {
            for (const auto& p : route) raw.emplace_back(p.x,p.y);
            for (const auto& p : traj) if (p.pos.allFinite()) candidate.push_back(p.pos);
        }
        if (validate(traj)) break;
        traj.clear();
    }

    // 两次平滑都不合格时，沿四邻域路径的可见栅格中心分段，拐点速度和加速度归零。
    if (traj.empty() && raw.size() >= 2) {
        auto centers = replan.fallback(*grid_map_,sx,sy,gx,gy);
        if (!centers.empty()) centers.emplace_back(goal.x, goal.y);
        double t = 0;
        if (!centers.empty()) traj.push_back({origin, Vec::Zero(), t});
        for (size_t i=0; i+1<centers.size();) {
            size_t j = centers.size()-1;
            while (j>i && replan.intersects(centers[i],centers[j],*grid_map_)) --j;
            if (j==i) { traj.clear(); break; }
            const Vec delta = centers[j]-centers[i];
            const double duration = std::max(.5, 1.875*delta.norm()/5.);
            const int count = static_cast<int>(std::ceil(duration/.1));
            for (int k=1; k<=count; ++k) {
                const double u = double(k)/count;
                const double f = u*u*u*(10+u*(-15+6*u));
                const double df = 30*u*u*(1-u)*(1-u)/duration;
                traj.push_back({centers[i]+delta*f, delta*df, t+duration*u});
            }
            t += duration;
            i = j;
        }
        if (!validate(traj)) traj.clear();
        else RCLCPP_INFO(get_logger(), "Validated piecewise grid trajectory");
    }
    replan.markers.markers.clear();
    replan.mark(0,raw,resolution);
    replan.mark(1,candidate,resolution);
    replan.mark(2,hits,resolution);
    replan.debug->publish(replan.markers);
    if (!traj.empty()) {
        replan.trajectory = std::move(traj);
        replan.progress = 0;
        publishTraj(replan.trajectory);
    } else {
        replan.failedMap = replan.blocked;
        replan.failedStart = start;
        replan.trajectory.clear();
        replan.progress = 0;
        RCLCPP_WARN(this->get_logger(), "No valid trajectory from (%f, %f) to (%f, %f)",
                    start.x, start.y, goal.x, goal.y);

        // 清空路径
        auto empty_path = std::make_unique<nav_msgs::msg::Path>();
        empty_path->header.stamp = this->now();
        empty_path->header.frame_id = "map";
        path_publisher_->publish(std::move(empty_path));
    
        // 清空轨迹
        auto empty_traj = std::make_unique<trajectory_msgs::msg::MultiDOFJointTrajectory>();
        empty_traj->header.stamp = this->now();
        empty_traj->header.frame_id = "map";
        traj_publisher_->publish(std::move(empty_traj));
    
        // 清空速度可视化
        visualization_msgs::msg::Marker clear_vel;
        clear_vel.header.stamp = this->now();
        clear_vel.header.frame_id = "map";
        clear_vel.action = visualization_msgs::msg::Marker::DELETEALL;
        trajvel_visual_publisher_->publish(clear_vel);
        
    }
    

}



void PathPlanningNode::publishPath(const std::vector<Eigen::Vector2d>& path) {
    auto path_msg = std::make_unique<nav_msgs::msg::Path>();
    path_msg->header.stamp = this->now();
    path_msg->header.frame_id = "map";

    // 填充路径位姿（栅格->米）
    for (const auto& point : path) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = path_msg->header;
        pose.pose.position.x = point.x() / resolution;
        pose.pose.position.y = point.y() / resolution;
        pose.pose.position.z = 0.0;
        pose.pose.orientation.w = 1.0;
        path_msg->poses.push_back(pose);
    }

    // 发布仅包含位姿的路径
    path_publisher_->publish(std::move(path_msg));
}
void PathPlanningNode::publishTraj(const std::vector<TrajOpt::Sample>& traj) {
    auto path_msg = std::make_unique<nav_msgs::msg::Path>();
    path_msg->header.stamp = this->now();
    path_msg->header.frame_id = "map";

    // 填充路径位姿（栅格->米）
    for (const auto& sample : traj) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = path_msg->header;
        pose.pose.position.x = sample.pos.x() / resolution;
        pose.pose.position.y = sample.pos.y() / resolution;
        pose.pose.position.z = 0.0;
        pose.pose.orientation.w = 1.0;
        path_msg->poses.push_back(pose);
    }

    // 发布仅包含位姿的路径
    path_publisher_->publish(std::move(path_msg));

    // 生成并发布带速度的轨迹（MultiDOFJointTrajectory）
    if (traj.empty()) {
        RCLCPP_WARN(this->get_logger(), "Attempted to publish empty trajectory!");
        return;
    }

    trajectory_msgs::msg::MultiDOFJointTrajectory traj_msg;
    traj_msg.header.stamp = this->now();
    traj_msg.header.frame_id = "map";
    traj_msg.joint_names.push_back("base_link");

    // 创建一个副本，对终点速度进行特殊处理
    std::vector<TrajOpt::Sample> processed_traj = traj;
    
    // 在轨迹末尾添加几个速度逐渐减小的点，确保机器人平稳停下
    if (processed_traj.size() > 2) {
        // 获取倒数第二个样本作为基准
        auto& last_sample = processed_traj.back();
        auto penultimate_sample = *(processed_traj.rbegin()+1);
        
        // 在最后添加2个额外的点，速度逐渐减小到0
        TrajOpt::Sample final_stop_point = last_sample;
        final_stop_point.vel = Eigen::Vector2d(0.0, 0.0);  // 最终速度为0
        final_stop_point.t = last_sample.t + 0.1;  // 时间稍微延后
        processed_traj.push_back(final_stop_point);
        
        // 再添加一个完全停止的点
        TrajOpt::Sample extra_stop_point = final_stop_point;
        extra_stop_point.t = final_stop_point.t + 0.2;  // 再延后0.2秒
        processed_traj.push_back(extra_stop_point);
    }

    for (const auto &sample : processed_traj) {
        double x = sample.pos.x() / resolution; // 转为米
        double y = sample.pos.y() / resolution;
        double vx = sample.vel.x() / resolution; // 转为 m/s
        double vy = sample.vel.y() / resolution;

        trajectory_msgs::msg::MultiDOFJointTrajectoryPoint point;

        geometry_msgs::msg::Transform tform;
        tform.translation.x = x;
        tform.translation.y = y;
        tform.translation.z = 0.0;
        tform.rotation.w = 1.0;
        point.transforms.push_back(tform);

        geometry_msgs::msg::Twist twist;
        twist.linear.x = vx;
        twist.linear.y = vy;
        twist.linear.z = 0.0;
        point.velocities.push_back(twist);

        // time_from_start 使用 sample.t
        double t = sample.t;
        builtin_interfaces::msg::Duration d;
        d.sec = static_cast<int32_t>(std::floor(t));
        d.nanosec = static_cast<uint32_t>((t - std::floor(t)) * 1e9);
        point.time_from_start = d;

        traj_msg.points.push_back(point);
    }

    traj_publisher_->publish(std::move(traj_msg));

    // 打印前若干点到终端以便快速验证
    // size_t print_n = std::min<size_t>(50, processed_traj.size());
    size_t print_n = processed_traj.size();
    RCLCPP_INFO(this->get_logger(), "Published trajectory with %zu points (showing first %zu):", processed_traj.size(), print_n);
    for (size_t i = 0; i < print_n; ++i) {
        const auto &s = processed_traj[i];
        double px = s.pos.x() / resolution;
        double py = s.pos.y() / resolution;
        double vx = s.vel.x() / resolution;
        double vy = s.vel.y() / resolution;
        double t = s.t;
        // RCLCPP_INFO(this->get_logger(), "  pt %zu: pos=(%.3f,%.3f) vel=(%.3f,%.3f) t=%.3f", i, px, py, vx, vy, t);
    }

    // 在 RViz 中显示速度向量（使用 LINE_LIST，每对点表示起点->速度终点）
    visualization_msgs::msg::Marker vel_marker;
    vel_marker.header.stamp = this->now();
    vel_marker.header.frame_id = "map";
    vel_marker.ns = "traj_vel";
    vel_marker.id = 0;
    vel_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    vel_marker.action = visualization_msgs::msg::Marker::ADD;
    vel_marker.scale.x = 0.02; // 线宽
    vel_marker.color.r = 1.0;
    vel_marker.color.g = 0.0;
    vel_marker.color.b = 0.0;
    vel_marker.color.a = 0.9;

    // 缩放因子用于将速度可视化成合适长度（秒）
    double vis_scale_s = 0.5;
    for (const auto &s : processed_traj) {
        geometry_msgs::msg::Point start, end;
        start.x = s.pos.x() / resolution;
        start.y = s.pos.y() / resolution;
        start.z = 0.0;
        end.x = start.x + (s.vel.x() / resolution) * vis_scale_s;
        end.y = start.y + (s.vel.y() / resolution) * vis_scale_s;
        end.z = 0.0;
        vel_marker.points.push_back(start);
        vel_marker.points.push_back(end);
    }

    if (!vel_marker.points.empty()) {
        trajvel_visual_publisher_->publish(std::move(vel_marker));
    }
    
    // 不再在这里发布动态点，改用定时器发布
}

void PathPlanningNode::loadGlobalMapFromPCD(){
    // 加载PCD文件
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

    // 优先从已安装/共享目录加载包资源；如果找不到则回退到相对路径
    std::string pcd_file_path;
    auto share_dir = ament_index_cpp::get_package_share_directory("small_point_lio");
    pcd_file_path = share_dir + "/pcd/RMUC2026.pcd";
     
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_file_path, *cloud) == -1) {
        RCLCPP_ERROR(this->get_logger(), "Couldn't read file %s", pcd_file_path.c_str());
        return;
    }
    
    RCLCPP_INFO(this->get_logger(), "Loaded %lu points from PCD file", cloud->size());

    // 初始化xyz坐标范围
    double min_x = std::numeric_limits<double>::max();
    double max_x = std::numeric_limits<double>::lowest();
    double min_y = std::numeric_limits<double>::max();
    double max_y = std::numeric_limits<double>::lowest();
    double min_z = std::numeric_limits<double>::max();
    double max_z = std::numeric_limits<double>::lowest();
    // 遍历点云数据，将点投影到2D栅格地图上
    for (const auto& point : cloud->points) {
        // 更新x，y，z的最大值和最小值
        min_x = std::min(min_x, static_cast<double>(point.x));
        max_x = std::max(max_x, static_cast<double>(point.x));
        min_y = std::min(min_y, static_cast<double>(point.y));
        max_y = std::max(max_y, static_cast<double>(point.y));
        min_z = std::min(min_z, static_cast<double>(point.z));
        max_z = std::max(max_z, static_cast<double>(point.z));
        // 只处理z轴在0.1m到1m范围内的点
        if (- point.z > global_z_min && - point.z < global_z_max) {
            // 将点云坐标转换为栅格坐标
            int grid_x = static_cast<int>((point.x + maptransform_x_)  * resolution );
            int grid_y = static_cast<int>((point.y + maptransform_y_)  * resolution );
            
            // 检查坐标是否在地图范围内
            if (grid_map_->isWithinBounds(grid_x, grid_y)) {
                // 设置为障碍物
                grid_map_->setObstacle(grid_x, grid_y, true);
                // 记录为静态障碍，后续局部刷新不应清除
                int64_t key = (static_cast<int64_t>(grid_x) << 32) | static_cast<uint32_t>(grid_y);
                static_obstacles_set_.insert(key);
            }
        }
    }
    RCLCPP_INFO(this->get_logger(), "Point cloud XYZ range: X(%.2f ~ %.2f), Y(%.2f ~ %.2f), Z(%.2f ~ %.2f)", 
                min_x, max_x, min_y, max_y, min_z, max_z);

    RCLCPP_INFO(this->get_logger(), "Global map loaded from PCD file and converted to occupancy grid");

}

// 发布栅格地图
void PathPlanningNode::mapPublishTimerCallback() {
    auto grid_msg = std::make_unique<nav_msgs::msg::OccupancyGrid>();    
    grid_msg->header.stamp = this->now();
    grid_msg->header.frame_id = "map";
    grid_msg->info.resolution = 1.0 / resolution;  // 栅格大小（米）
    grid_msg->info.width = grid_map_->getSizeX();
    grid_msg->info.height = grid_map_->getSizeY();
    
    // 设置地图原点（根据实际需求调整）
    grid_msg->info.origin.position.x = 0.0;
    grid_msg->info.origin.position.y = 0.0;
    grid_msg->info.origin.position.z = 0.0;
    grid_msg->info.origin.orientation.w = 1.0;
    
    grid_msg->data.resize(grid_msg->info.width * grid_msg->info.height, 0);

    // 自行设置障碍物用于测试
    // obstacle_sim(grid_map_);
    
    // 填充地图数据
    for (int x = 0; x < grid_map_->getSizeX(); ++x) {
        for (int y = 0; y < grid_map_->getSizeY(); ++y) {
            int index = y * grid_msg->info.width + x;
            if (grid_map_->isObstacle(x, y) == true) {
                grid_msg->data[index] = 100;
            }
            else if (grid_map_->isInflatedObstacle(x, y) == true){
                grid_msg->data[index] = 50;
            }
            else
            grid_msg->data[index] = 0;

        }
    }

    // 发布栅格可视化
    publishGridCells(grid_map_);

    map_publisher_->publish(std::move(grid_msg));
    RCLCPP_DEBUG(this->get_logger(), "Grid map published with size %dx%d", 
                grid_msg->info.width, grid_msg->info.height);

}

// 栅格可视化
void PathPlanningNode::publishGridCells(const std::shared_ptr<GridMap>& map)
{
    auto marker = std::make_unique<visualization_msgs::msg::Marker>();
    
    marker->header.stamp = this->now();
    marker->header.frame_id = "map";
    marker->ns = "gridcells";
    marker->id = 0;
    marker->type = visualization_msgs::msg::Marker::LINE_LIST;
    marker->action = visualization_msgs::msg::Marker::ADD;
    
    // 设置线宽
    marker->scale.x = 0.01;  // 线宽
    
    // 设置颜色（蓝色）
    marker->color.r = 0.2;
    marker->color.g = 0.2;
    marker->color.b = 1.0;
    marker->color.a = 0.7;

    // 计算地图物理尺寸
    double width_m = map->getSizeX() * (1.0 / resolution);
    double height_m = map->getSizeY() * (1.0 / resolution);

    // 抬高到0.5米高度（避免地面遮挡）
    double z_height = 0.5;
    
    // 添加水平线
    for (int y = 0; y <= map->getSizeY(); ++y) {
        double y_coord = y * (1.0 / resolution);
        
        // 左端点
        geometry_msgs::msg::Point p1;
        p1.x = 0.0;
        p1.y = y_coord;
        p1.z = 0.1;  // 稍微抬高，避免与地面重合
        
        // 右端点
        geometry_msgs::msg::Point p2;
        p2.x = map->getSizeX() * (1.0 / resolution);
        p2.y = y_coord;
        p2.z = 0.1;
        
        marker->points.push_back(p1);
        marker->points.push_back(p2);
    }
    
    // 添加垂直线
    for (int x = 0; x <= map->getSizeX(); ++x) {
        double x_coord = x * (1.0 / resolution);
        
        // 下端点
        geometry_msgs::msg::Point p1;
        p1.x = x_coord;
        p1.y = 0.0;
        p1.z = 0.1;
        
        // 上端点
        geometry_msgs::msg::Point p2;
        p2.x = x_coord;
        p2.y = map->getSizeY() * (1.0 / resolution);
        p2.z = 0.1;
        
        marker->points.push_back(p1);
        marker->points.push_back(p2);
    }
    
    grid_cells_publisher_->publish(std::move(marker));
    RCLCPP_DEBUG(this->get_logger(), "Grid cells published with size %dx%d", 
                map->getSizeX(), map->getSizeY());
}
// 发布安全走廊
void PathPlanningNode::publishCorridors(const std::vector<SafeTravelCorridor2D::Polyhedron2D>& corridors) {
    auto marker_array = std::make_unique<visualization_msgs::msg::MarkerArray>();
    
    // 清除之前的标记
    visualization_msgs::msg::Marker clear_marker;
    clear_marker.header.frame_id = "map";
    clear_marker.header.stamp = this->now();
    clear_marker.ns = "corridors";
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array->markers.push_back(clear_marker);
    
    // 创建单个marker包含所有走廊
    visualization_msgs::msg::Marker corridor_marker;
    corridor_marker.header.frame_id = "map";
    corridor_marker.header.stamp = this->now();
    corridor_marker.ns = "corridors";
    corridor_marker.id = 0;
    corridor_marker.type = visualization_msgs::msg::Marker::LINE_LIST;  // 线段列表
    corridor_marker.action = visualization_msgs::msg::Marker::ADD;
    
    // 样式设置
    corridor_marker.scale.x = 0.01;  // 线宽
    corridor_marker.color.r = 0.5;  // 深绿色
    corridor_marker.color.g = 0.0;
    corridor_marker.color.b = 0.5;
    corridor_marker.color.a = 1.0;
    
    // 为每个走廊添加线段
    for (const auto& corridor : corridors) {
        if (corridor.vertices.size() < 2) continue;
        
        // 添加多边形的边
        for (size_t i = 0; i < corridor.vertices.size(); ++i) {
            size_t next_i = (i + 1) % corridor.vertices.size();
            
            // 第一个点
            geometry_msgs::msg::Point p1;
            p1.x = corridor.vertices[i].x()/resolution;
            p1.y = corridor.vertices[i].y()/resolution;
            p1.z = 0.1;
            corridor_marker.points.push_back(p1);
            
            // 第二个点
            geometry_msgs::msg::Point p2;
            p2.x = corridor.vertices[next_i].x()/resolution;
            p2.y = corridor.vertices[next_i].y()/resolution;
            p2.z = 0.1;
            corridor_marker.points.push_back(p2);
        }
    }
    
    if (!corridor_marker.points.empty()) {
        marker_array->markers.push_back(corridor_marker);
    }
    
    corridor_publisher_->publish(std::move(marker_array));
    RCLCPP_INFO(this->get_logger(), "Published corridors with %zu points", 
                corridor_marker.points.size());
}

// 设置用于仿真的障碍物
void PathPlanningNode::obstacle_sim(const std::shared_ptr<GridMap>& map){
    // 在地图中添加一些模拟障碍物
    // 1. 创建一个L形墙壁障碍物
    for (int x = 30; x < 35; ++x) {
        for (int y = 30; y < 150; ++y) {
            map->setObstacle(x, y, true);
        }
    }
    
    for (int x = 35; x < 60; ++x) {
        for (int y = 30; y < 35; ++y) {
            map->setObstacle(x, y, true);
        }
    }
    
    // 2. 创建两个矩形障碍物
    for (int x = 65; x < 100; ++x) {
        for (int y = 50; y < 80; ++y) {
            map->setObstacle(x, y, true);
        }
    }
    
    for (int x = 65; x < 100; ++x) {
        for (int y = 100; y < 140; ++y) {
            map->setObstacle(x, y, true);
        }
    }
    
    // 3. 创建一个圆形障碍物（近似）
    int center_x = 120;
    int center_y = 60;
    int radius = 15;
    for (int x = center_x - radius; x <= center_x + radius; ++x) {
        for (int y = center_y - radius; y <= center_y + radius; ++y) {
            if ((x - center_x) * (x - center_x) + (y - center_y) * (y - center_y) <= radius * radius) {
                map->setObstacle(x, y, true);
            }
        }
    }
    
    // 4. 创建一个长条形障碍物（横向）
    for (int x = 140; x < 190; ++x) {
        for (int y = 100; y < 105; ++y) {
            map->setObstacle(x, y, true);
        }
    }
    
    // 5. 创建一些小的独立障碍物
    map->setObstacle(180, 30, true);
    map->setObstacle(200, 70, true);
    map->setObstacle(150, 150, true);

    // RCLCPP_INFO(this->get_logger(), "Simulated obstacles added to map");
}
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PathPlanningNode>();
    rclcpp::spin(node);
    // 在 ROS 中间件销毁前释放 try2 持有的两个发布者。
    replan.scan_ready.reset();
    replan.debug.reset();
    node.reset();
    rclcpp::shutdown();
    return 0;
}
