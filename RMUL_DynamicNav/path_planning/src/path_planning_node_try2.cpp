#include "PathPlanningNode.h"
#include "FixedMinco.h"
#include <Eigen/Dense>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <stdexcept>
#include <limits>
#include <cstdint>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "trajectory_msgs/msg/multi_dof_joint_trajectory.hpp"
#include <cmath>
#include <tf2/LinearMath/Quaternion.hpp>  // 添加用于创建四元数的头文件
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>  // 添加tf2转换头文件

#include <algorithm>
#include <vector>

namespace {
// 本文件的 main 只启动一个节点，所有回调由单线程执行器串行调用。
struct ReplanState {
    Eigen::Vector2d velocity=Eigen::Vector2d::Zero(), acceleration=Eigen::Vector2d::Zero();
    double stamp=0.;
    MapNode goal;
    bool active = false, retryAtRest = false;
    std::vector<TrajOpt::Sample> trajectory;
    size_t progress = 0;
    int clear_frames = 0;
    int64_t clearance_stamp = 0;
    int64_t next_margin_check = 0;
    std::vector<unsigned char> blocked;
    std::vector<std::pair<int,int>> hits;
    int height = 0;
    std::vector<int> base;
    std::vector<unsigned char> failedMap;
    MapNode failedStart;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr debug;
    visualization_msgs::msg::MarkerArray markers;

    void mark(int id, const std::vector<Eigen::Vector2d>& points, double scale) {
        visualization_msgs::msg::Marker m;
        m.header.frame_id = "map";
        m.ns = id == 0 ? "AStar" : id == 1 ? "MINCO" : "Collision";
        m.id = id;
        m.type = id == 2 ? m.SPHERE_LIST : m.LINE_STRIP;
        m.action = points.empty() ? m.DELETE : m.ADD;
        m.pose.orientation.w = 1;
        m.scale.x = m.scale.y = m.scale.z = id == 2 ? .24 : id == 1 ? .085 : .04;
        m.color.a = .95;
        m.color.r = id == 1 ? 0.f : 1.f;
        m.color.g = id == 2 ? 0.f : .65f;
        m.color.b = id == 1 ? .32f : 0.f;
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
                    Eigen::Vector2d* hit = nullptr, const GridMap* map = nullptr) const {
        if (blocked.empty() && !map) return false;
        int x = static_cast<int>(std::floor(a.x())), y = static_cast<int>(std::floor(a.y()));
        const int end_x = static_cast<int>(std::floor(b.x())), end_y = static_cast<int>(std::floor(b.y()));
        const int sx = end_x > x ? 1 : -1, sy = end_y > y ? 1 : -1;
        const double dx = std::abs(b.x() - a.x()), dy = std::abs(b.y() - a.y());
        double tx = std::abs(x + (sx > 0) - a.x()), ty = std::abs(y + (sy > 0) - a.y());
        auto closed=[&](int col,int row) {
            return (map && (!map->isWithinBounds(col,row) || map->getGridCellValue(col,row))) ||
                   (!blocked.empty() && (col<0 || row<0 || row>=height ||
                     index(col,row)>=blocked.size() || blocked[index(col,row)]));
        };
        while (true) {
            if (closed(x,y)) {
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
                if (closed(x+sx,y) || closed(x,y+sy)) {
                    if (hit) *hit = closed(x+sx,y) ?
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

    bool collision(const std::vector<TrajOpt::Sample>& samples, size_t first,
                   const Eigen::Vector2d& position) const {
        Eigen::Vector2d previous = position;
        for (size_t i = first; i < samples.size(); ++i) {
            if (!samples[i].pos.allFinite() || intersects(previous, samples[i].pos)) return true;
            previous = samples[i].pos;
        }
        return false;
    }

    static double length(const std::vector<TrajOpt::Sample>& path, size_t first,
                         Eigen::Vector2d position) {
        double distance=0.;
        for (size_t i=first; i<path.size(); ++i) {
            distance+=(path[i].pos-position).norm();
            position=path[i].pos;
        }
        return distance;
    }

    // Distance in cells to actual returns only. The hard 9x9 map stays
    // unchanged, even when the only safe passage is narrow.
    double margin(const std::vector<TrajOpt::Sample>& path, size_t first) const {
        double best=std::numeric_limits<double>::infinity();
        for (size_t i=first; i<path.size(); ++i) {
            const auto& p=path[i].pos;
            for (const auto& [x,y]:hits)
                best=std::min(best,std::max(std::abs(p.x()-x-.5),std::abs(p.y()-y-.5)));
        }
        return best;
    }

    bool preferWider(int64_t scan_stamp) {
        if (trajectory.empty() || hits.empty() || scan_stamp<next_margin_check) return false;
        // A previously hidden far corner can come into view midway through
        // the turn. Allow half a cell for quantisation plus tracking error.
        if (margin(trajectory,progress)>=5.7) return false;
        next_margin_check=scan_stamp+300000000;
        return true;
    }

    // A crossing car can clear the direct route while a long arc is still
    // feasible. Only try a shortcut after three fresh
    // observations of a clear strip. Distances here are in 10 cm cells.
    bool shortcutReady(const MapNode& current, const GridMap& map, int64_t scan_stamp) {
        if (trajectory.empty() || scan_stamp<=clearance_stamp) return false;
        if (scan_stamp-clearance_stamp>350000000) clear_frames=0;
        clearance_stamp=scan_stamp;
        const Eigen::Vector2d from(current.x,current.y), to(goal.x,goal.y);
        const double direct=(to-from).norm();
        if (direct<6. || length(trajectory,progress,from)<direct+5.) {
            clear_frames=0;
            return false;
        }
        // Rejoining is optional. Require free space on both sides as well
        // as on the centreline. Never promote an unobserved shortcut.
        for (int dx=-3; dx<=3; ++dx) for (int dy=-3; dy<=3; ++dy) {
            const Eigen::Vector2d shift(dx,dy);
            if (intersects(from+shift,to+shift,nullptr,&map)) {
                clear_frames=0;
                return false;
            }
        }
        if (clear_frames>=3) return false;
        return ++clear_frames==3;
    }

    bool needsPlan(const MapNode& current) {
        const Eigen::Vector2d position(current.x, current.y);
        // Grid equality can still leave >10 cm to the requested pose.
        if ((position-Eigen::Vector2d(goal.x,goal.y)).norm() < .35) {
            active = false;
            trajectory.clear();
            return false;
        }
        if (trajectory.empty())
            return (retryAtRest && velocity.norm()<.01 && acceleration.norm()<.01) || std::floor(current.x) != std::floor(failedStart.x) ||
                   std::floor(current.y) != std::floor(failedStart.y) || blocked != failedMap;
        double best = std::numeric_limits<double>::infinity();
        for (size_t i = progress; i < trajectory.size(); ++i) {
            const double distance = (trajectory[i].pos - position).squaredNorm();
            if (distance < best) {
                best = distance;
                progress = i;
            }
        }
        return collision(trajectory, progress, position);
    }
};
ReplanState replan;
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
    declare_parameter<bool>("field_mode",false);
    const auto reference_speed=declare_parameter<double>("reference_speed",.12);
    if (!(reference_speed>0 && reference_speed<=.5))
        throw std::invalid_argument("reference_speed must be in (0,0.5] m/s");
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

    // 初始化TF2相关
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // 在节点启动时读取static_odom_to_map变换
    if (declare_parameter<bool>("use_odom_tf", true)) initializeOdomToMapTransform();

    replan.debug = create_publisher<visualization_msgs::msg::MarkerArray>(
        "/replan_debug", rclcpp::QoS(1).transient_local());
    // 订阅Odometry话题
    odometry_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/Odometry", 10,
        std::bind(&PathPlanningNode::odometryCallback, this, std::placeholders::_1));

    // 订阅PointCloud2话题
    pointcloud_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/cloud_registered", 10,
        std::bind(&PathPlanningNode::pointcloudCallback, this, std::placeholders::_1));

    // 订阅rviz2的2D Goal话题
    goal_subscriber_ = this->create_subscription<geometry_msgs::msg::PoseStamped>( "/goal_pose", 10,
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

    // 设置地图发布定时器（5Hz频率）
    map_publish_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(200),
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

    // 保留连续坐标，只在访问栅格和搜索时取整。
    current_position_.x = raw_x * resolution;
    current_position_.y = raw_y * resolution;
    const auto& twist=msg->twist.twist.linear;
    Eigen::Vector2d vel(twist.x*resolution,twist.y*resolution);
    double t=rclcpp::Time(msg->header.stamp).seconds();
    double dt=t-replan.stamp;
    if(!vel.allFinite() || dt<=0) return;
    // After a stop, the finite difference of the last braking step points
    // backwards. Feeding that impulse into MINCO can make the next arc
    // reverse toward the obstacle. Keep measured velocity, and discard
    // the stale derivative only at rest (under 5 mm/s) or after a gap.
    if(dt>.25 || vel.norm()<.005*resolution) replan.acceleration.setZero();
    else if(dt>=.015) {
        replan.acceleration=.65*replan.acceleration+.35*(vel-replan.velocity)/dt;
        if(replan.acceleration.norm()>7.) replan.acceleration.normalize(), replan.acceleration*=7.;
    } else return;
    replan.velocity=vel;
    replan.stamp=t;
}
// 设置局部地图障碍物
void PathPlanningNode::pointcloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    // 检查是否是第一次接收到点云消息
    static auto last_update_time = this->now();
    auto current_time = this->now();

    // Leave timing margin for the 10 Hz source so a 99 ms frame is not lost.
    if ((current_time - last_update_time).seconds() < 0.06) {
        return;
    }

    // 更新最后更新时间
    last_update_time = current_time;
    // 处理点云数据，更新障碍物地图
    std::vector<int> current_obstacles;
    replan.hits.clear();
    auto now = this->now();

    // 解析点云数据
    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
        // 检查z坐标是否在0.1m到1m范围内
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
                // Private binary grid cloud, not raw LiDAR. Only the .55 m
                // tag denotes an actual hit. Both tags remain impassable.
                if (*iter_z>.5) replan.hits.emplace_back(grid_x,grid_y);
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

    const auto scan_stamp=rclcpp::Time(msg->header.stamp).nanoseconds();
    if (replan.active && replan.needsPlan(current_position_)) {
        replan.clear_frames=0;
        RCLCPP_INFO(this->get_logger(), "Replanning from current position after map update");
        planPath(current_position_, replan.goal);
    } else if (replan.active && replan.shortcutReady(current_position_,*grid_map_,scan_stamp)) {
        planPath(current_position_,replan.goal,Reason::Shortcut);
    } else if (replan.active && replan.preferWider(scan_stamp)) {
        planPath(current_position_,replan.goal,Reason::Wider);
    }
}

// 设置目标
void PathPlanningNode::goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    // 处理新的目标点（目标点已经在map坐标系下）
    MapNode goal(msg->pose.position.x * resolution, msg->pose.position.y * resolution);

    double goal_map_x = goal.x / resolution;
    double goal_map_y = goal.y / resolution;

    RCLCPP_INFO(this->get_logger(), "New goal received (grid): (%f, %f), (m): (%f, %f)",
               goal.x, goal.y, goal_map_x, goal_map_y);

    RCLCPP_DEBUG(this->get_logger(), "Current start (grid): (%f, %f)", current_position_.x, current_position_.y);

    replan.goal = goal;
    replan.clear_frames=0;
    replan.next_margin_check=0;
    replan.active = goal.x >= 0 && goal.y >= 0 && goal.x < map_size_x_ && goal.y < map_size_y_;
    replan.trajectory.clear();
    replan.progress = 0;
    // 执行A*路径规划
    planPath(current_position_, goal);
}

// 规划路径，主要
void PathPlanningNode::planPath(const MapNode& start, const MapNode& goal, Reason reason) {
    // 诊断信息：打印起点/终点栅格坐标及对应是否为障碍或越界
    auto index = [](double value, int count) {
        return value >= 0 && value < count ? static_cast<int>(value) : -1;
    };
    int sx = index(start.x, map_size_x_);
    int sy = index(start.y, map_size_y_);
    int gx = index(goal.x, map_size_x_);
    int gy = index(goal.y, map_size_y_);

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
    }

    if (start_is_obst || start_is_inflated) {
        RCLCPP_WARN(this->get_logger(), "Start position is inside an obstacle or inflated area (grid %d,%d)", sx, sy);
    }
    if (goal_is_obst || goal_is_inflated) {
        RCLCPP_WARN(this->get_logger(), "Goal position is inside an obstacle or inflated area (grid %d,%d)", gx, gy);
    }

    using Vec = Eigen::Vector2d;
    const Vec origin(start.x, start.y);
    std::vector<TrajOpt::Sample> traj;
    std::vector<Vec> raw, candidate, hits;
    auto validate = [&](const auto& samples) {
        Vec previous = origin;
        for (const auto& sample : samples) {
            if (!sample.pos.allFinite() || !sample.vel.allFinite() || !std::isfinite(sample.t))
                return false;
            Vec hit;
            if (replan.intersects(previous, sample.pos, &hit, grid_map_.get())) {
                hits.push_back(hit);
                const bool dynamic = grid_map_->isWithinBounds(int(hit.x()),int(hit.y())) &&
                    !replan.blocked.empty() && replan.blocked[replan.index(int(hit.x()), int(hit.y()))];
                RCLCPP_WARN(get_logger(), "Collision (%s) at (%.2f, %.2f) m",
                    dynamic ? "dynamic" : "static/bounds", hit.x()/resolution, hit.y()/resolution);
                return false;
            }
            previous = sample.pos;
        }
        return !samples.empty() && (samples.front().pos - origin).norm() < .01 &&
               (samples.back().pos - Vec(goal.x,goal.y)).norm() < .01;
    };
    auto simplify = [&](std::vector<Vec> points) {
        std::vector<Vec> turns;
        if(points.size()<2) return turns;
        points.front()=origin;
        points.back()=Vec(goal.x,goal.y);
        turns.push_back(origin);
        for(size_t i=0;i+1<points.size();) {
            size_t j=points.size()-1;
            while(j>i && replan.intersects(points[i],points[j],nullptr,grid_map_.get())) --j;
            if(j==i) return std::vector<Vec>{};
            turns.push_back(points[j]);
            i=j;
        }
        return turns;
    };
    bool minco_ok=false;
    const Vec v=replan.velocity, a=replan.acceleration;
    if(start_in_bounds && goal_in_bounds && !grid_map_->getGridCellValue(sx,sy)
            && !grid_map_->getGridCellValue(gx,gy)) {
        // Try a wider detour first only when the direct segment is blocked.
        // The callback is single-threaded. Restore the exact binary grid even
        // on failure, before publishing or falling back to the normal search.
        if (!replan.hits.empty() && (reason==Reason::Wider ||
                replan.intersects(origin,Vec(goal.x,goal.y),nullptr,grid_map_.get()))) {
            struct Restore {
                GridMap& map;
                std::vector<std::tuple<int,int,int>> saved;
                ~Restore() { map.restoreAreaState(saved); }
            } restore{*grid_map_,{}};
            // Prefer a smooth arc clear of real hits, with a taper near
            // endpoints. No extra exclusion around unknown cells. If the
            // preference closes a narrow passage, retry on the original map.
            // About 1.5 body widths for a moving return in open space.
            // Leave room for MINCO to cut inside the polyline on a turn.
            constexpr int preferred=9; // 0.9 m from hit centres, soft only
            for (auto [cx,cy]:replan.hits) {
                for (int x=std::max(0,cx-preferred);x<=std::min(cx+preferred,map_size_x_-1);++x)
                for (int y=std::max(0,cy-preferred);y<=std::min(cy+preferred,map_size_y_-1);++y) {
                    if (grid_map_->getGridCellValue(x,y)) continue;
                    const int d=std::min(std::max(std::abs(x-sx),std::abs(y-sy)),
                                         std::max(std::abs(x-gx),std::abs(y-gy)));
                    const double radius=std::min(double(preferred),4.5+.65*d);
                    if ((x-cx)*(x-cx)+(y-cy)*(y-cy) >= radius*radius) continue;
                    restore.saved.emplace_back(x,y,0);
                    grid_map_->setGridCellValue(x,y,2);
                }
            }
            if (!restore.saved.empty()) {
                for (const auto& p:astar_->Search(MapNode(sx,sy),MapNode(gx,gy)))
                    raw.emplace_back(p.x+.5,p.y+.5);
                auto turns=simplify(raw);
                // Smoothing can use the original safe space near the turns.
                // The soft preference is never a hard restriction.
                grid_map_->restoreAreaState(restore.saved);
                restore.saved.clear();
                traj=fixed_trial::roundRoute(turns,v,a,validate);
                if (!traj.empty()) {
                    publishCorridors(corridor_generator_->buildCorridor(turns,32,10));
                    minco_ok=true;
                    for(const auto& p:traj) candidate.push_back(p.pos);
                    RCLCPP_INFO(get_logger(),"MINCO accepted wider detour");
                } else raw.clear();
            }
        }
        if (traj.empty()) {
            auto route=astar_->Search(MapNode(sx,sy),MapNode(gx,gy));
            for(const auto& p:route) raw.emplace_back(p.x+.5,p.y+.5);
            if(raw.size()==1 && (origin-Vec(goal.x,goal.y)).norm()>.01)
                raw.push_back(Vec(goal.x,goal.y));
            if(raw.size()>=2) {
                // Prefer paths with extra clearance, but validate against the original inflation.
                auto turns=simplify(raw);
                if(turns.size()>=2) publishCorridors(corridor_generator_->buildCorridor(turns,32,10));
                traj=fixed_trial::roundRoute(turns,v,a,validate);
                if(traj.empty()) {
                    auto centers=replan.fallback(*grid_map_,sx,sy,gx,gy);
                    turns=simplify(centers);
                    traj=fixed_trial::roundRoute(turns,v,a,validate);
                }
                minco_ok=!traj.empty();
                if(minco_ok) {
                    for(const auto& p:traj) candidate.push_back(p.pos);
                    RCLCPP_INFO(get_logger(),"MINCO accepted T=%.2f v0=(%.3f,%.3f) a0=(%.3f,%.3f)",
                        traj.back().t,v.x()/resolution,v.y()/resolution,a.x()/resolution,a.y()/resolution);
                } else if(v.norm()<.01 && a.norm()<.01) {
                    // Last resort: stop at each vertex. Quintic rest-to-rest has
                    // peak speed 1.875*d/T and peak acceleration 10/sqrt(3)*d/T^2.
                    double t=0;
                    traj.push_back({origin,Vec::Zero(),t});
                    for(size_t i=1;i<turns.size();++i) {
                        Vec d=turns[i]-turns[i-1];
                        double T=std::max({.5,1.875*d.norm()/5.,std::sqrt(5.78*d.norm()/7.)});
                        int n=int(std::ceil(T/.035));
                        for(int k=1;k<=n;++k) {
                            double u=double(k)/n;
                            traj.push_back({turns[i-1]+d*(u*u*u*(10+u*(-15+6*u))),
                                d*(30*u*u*(1-u)*(1-u)/T),t+u*T});
                        }
                        t+=T;
                    }
                    if(!validate(traj)) traj.clear();
                    else RCLCPP_WARN(get_logger(),"STOP-TURN fallback");
                }
            }
        }
    }
    if (reason==Reason::Wider) {
        // The old path is valid. Only switch for a measured improvement,
        // without forcing a trip around a distant wall.
        if (traj.empty() ||
            replan.margin(traj,0)<replan.margin(replan.trajectory,replan.progress)+.3 ||
            replan.length(traj,0,origin)>replan.length(replan.trajectory,replan.progress,origin)+15.)
            return;
        RCLCPP_INFO(get_logger(),"Accepted wider route after new obstacle returns");
    } else if (reason==Reason::Shortcut) {
        // needsPlan() already checked the current route on this same map.
        // Never discard that valid route just because a shortcut failed.
        if (traj.empty() || replan.length(traj,0,origin)+3. >=
                            replan.length(replan.trajectory,replan.progress,origin)) {
            // A different velocity a few frames later may allow a smooth turn.
            replan.clear_frames=0;
            return;
        }
        RCLCPP_INFO(get_logger(),"Accepted shorter route after three clear scans");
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
        replan.retryAtRest=!raw.empty() && (v.norm()>=.01 || a.norm()>=.01);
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



// 发布路径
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
    // The low-speed controller must see a reference it can follow. Stretch
    // every segment by the same factor, so cubic interpolation preserves the
    // validated geometry and acceleration falls with the square of time.
    const double limit=get_parameter("reference_speed").as_double()*resolution;
    double stretch=1.;
    for (const auto& s:processed_traj) stretch=std::max(stretch,s.vel.norm()/limit);
    for (auto& s:processed_traj) {
        s.t*=stretch;
        s.vel/=stretch;
    }

    // 在轨迹末尾添加几个速度逐渐减小的点，确保机器人平稳停下
    if (processed_traj.size() > 2) {
        // 获取倒数第二个样本作为基准
        const auto last_sample = processed_traj.back();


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

    RCLCPP_INFO(get_logger(), "Published trajectory with %zu points", processed_traj.size());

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

void PathPlanningNode::loadGlobalMapFromPCD() {
    const double scale = declare_parameter<double>("pcd_scale", 0.001);
    const auto path = declare_parameter<std::string>("map_pcd_file",
        ament_index_cpp::get_package_share_directory("path_planning") + "/maps/RMUL2026.pcd");
    pcl::PointCloud<pcl::PointXYZ> cloud;
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(path, cloud) < 0 || cloud.empty())
        throw std::runtime_error("Cannot read RMUL point cloud: " + path);
    if (!std::isfinite(scale) || scale <= 0 || !(global_z_min < global_z_max))
        throw std::runtime_error("Invalid PCD scale or Z filter");

    // 同时保留落在外框最大边界的点。超出地图的点不投影到边界。
    auto cell = [this](double meters, int count) {
        const double v = meters * resolution;
        if (!std::isfinite(v) || v < -1e-6 || v > count + 1e-6) return -1;
        return std::clamp(static_cast<int>(std::floor(v)), 0, count - 1);
    };
    int occupied = 0;
    for (const auto& p : cloud) {
        const double z = p.z * scale;
        if (!(global_z_min < z && z < global_z_max)) continue;
        const int x = cell(p.x * scale + maptransform_x_, map_size_x_);
        const int y = cell(p.y * scale + maptransform_y_, map_size_y_);
        if (x < 0 || y < 0 || grid_map_->isObstacle(x, y)) continue;
        grid_map_->setObstacle(x, y, true);
        ++occupied;
    }
    if (!occupied || occupied == map_size_x_ * map_size_y_)
        throw std::runtime_error("Invalid map. Check PCD units, Z and XY offsets.");
    RCLCPP_INFO(get_logger(), "Map %s, %zu points, %dx%d cells, %d occupied",
                path.c_str(), cloud.size(), map_size_x_, map_size_y_, occupied);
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

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<PathPlanningNode>());
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("path_planning"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    replan.debug.reset();
    rclcpp::shutdown();
    return 0;
}
