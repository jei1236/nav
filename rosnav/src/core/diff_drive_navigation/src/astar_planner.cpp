#include "diff_drive_navigation/astar_planner.h"

AStarPlanner::AStarPlanner() : nh_("~") {}

void AStarPlanner::setMap(const nav_msgs::OccupancyGrid::ConstPtr& map) {
    map_ = *map;
    ROS_INFO("Map received: width=%d, height=%d, resolution=%.2fm",
             map_.info.width, map_.info.height, map_.info.resolution);
}

bool AStarPlanner::isInsideMap(int x, int y) {
    return (x >= 0 && x < map_.info.width && y >= 0 && y < map_.info.height);
}

bool AStarPlanner::isFree(int x, int y) {
    if (!isInsideMap(x, y)) return false;
    
    int index = y * map_.info.width + x;
    // 占用概率小于50%视为可通行
    return (map_.data[index] < 50 && map_.data[index] != -1);
}

double AStarPlanner::heuristic(int x1, int y1, int x2, int y2) {
    // 欧几里得距离作为启发式函数
    double dx = x1 - x2;
    double dy = y1 - y2;
    return sqrt(dx*dx + dy*dy) * map_.info.resolution;
}

void AStarPlanner::worldToGrid(double x, double y, int& grid_x, int& grid_y) {
    grid_x = static_cast<int>((x - map_.info.origin.position.x) / map_.info.resolution);
    grid_y = static_cast<int>((y - map_.info.origin.position.y) / map_.info.resolution);
}

void AStarPlanner::gridToWorld(int grid_x, int grid_y, double& x, double& y) {
    x = map_.info.origin.position.x + (grid_x + 0.5) * map_.info.resolution;
    y = map_.info.origin.position.y + (grid_y + 0.5) * map_.info.resolution;
}

std::vector<Node*> AStarPlanner::getNeighbors(Node* node) {
    std::vector<Node*> neighbors;
    // 8个方向的邻居
    int dirs[8][2] = {{-1, -1}, {-1, 0}, {-1, 1},
                      {0, -1},          {0, 1},
                      {1, -1},  {1, 0}, {1, 1}};
    
    for (auto& dir : dirs) {
        int x = node->x + dir[0];
        int y = node->y + dir[1];
        
        if (isInsideMap(x, y) && isFree(x, y)) {
            neighbors.push_back(new Node(x, y));
        }
    }
    
    return neighbors;
}

std::vector<geometry_msgs::PoseStamped> AStarPlanner::planPath(
    const geometry_msgs::PoseStamped& start, 
    const geometry_msgs::PoseStamped& goal) {
    
    std::vector<geometry_msgs::PoseStamped> path;
    
    if (map_.data.empty()) {
        ROS_ERROR("Map is empty, cannot plan path");
        return path;
    }
    
    // 将起点和目标点转换为网格坐标
    int start_x, start_y, goal_x, goal_y;
    worldToGrid(start.pose.position.x, start.pose.position.y, start_x, start_y);
    worldToGrid(goal.pose.position.x, goal.pose.position.y, goal_x, goal_y);
    
    // 检查起点和目标点是否有效
    if (!isFree(start_x, start_y)) {
        ROS_ERROR("Start position is occupied or out of bounds");
        return path;
    }
    
    if (!isFree(goal_x, goal_y)) {
        ROS_ERROR("Goal position is occupied or out of bounds");
        return path;
    }
    
    // 初始化开放列表和封闭列表
    std::priority_queue<Node*, std::vector<Node*>, CompareNode> open_list;
    std::vector<Node*> closed_list;
    
    // 创建起点节点
    Node* start_node = new Node(start_x, start_y);
    start_node->h_cost = heuristic(start_x, start_y, goal_x, goal_y);
    open_list.push(start_node);
    
    bool found_goal = false;
    Node* current_node = nullptr;
    
    // A*算法主循环
    while (!open_list.empty()) {
        // 获取f_cost最小的节点
        current_node = open_list.top();
        open_list.pop();
        
        // 检查是否到达目标
        if (current_node->x == goal_x && current_node->y == goal_y) {
            found_goal = true;
            break;
        }
        
        // 将当前节点添加到封闭列表
        closed_list.push_back(current_node);
        
        // 获取邻居节点
        std::vector<Node*> neighbors = getNeighbors(current_node);
        
        for (Node* neighbor : neighbors) {
            // 检查邻居是否在封闭列表中
            bool in_closed = false;
            for (Node* n : closed_list) {
                if (n->x == neighbor->x && n->y == neighbor->y) {
                    in_closed = true;
                    break;
                }
            }
            if (in_closed) {
                delete neighbor;
                continue;
            }
            
            // 计算暂定g_cost
            double tentative_g_cost = current_node->g_cost + 
                heuristic(current_node->x, current_node->y, neighbor->x, neighbor->y);
            
            // 检查邻居是否在开放列表中
            bool in_open = false;
            std::vector<Node*> temp_open;
            
            while (!open_list.empty()) {
                Node* n = open_list.top();
                open_list.pop();
                
                if (n->x == neighbor->x && n->y == neighbor->y) {
                    in_open = true;
                    if (tentative_g_cost < n->g_cost) {
                        n->g_cost = tentative_g_cost;
                        n->parent = current_node;
                    }
                    temp_open.push_back(n);
                    break;
                }
                temp_open.push_back(n);
            }
            
            // 将节点放回开放列表
            for (Node* n : temp_open) {
                open_list.push(n);
            }
            
            // 如果不在开放列表中，添加进去
            if (!in_open) {
                neighbor->g_cost = tentative_g_cost;
                neighbor->h_cost = heuristic(neighbor->x, neighbor->y, goal_x, goal_y);
                neighbor->parent = current_node;
                open_list.push(neighbor);
            }
        }
    }
    
    // 回溯路径
    if (found_goal && current_node != nullptr) {
        Node* temp = current_node;
        while (temp != nullptr) {
            geometry_msgs::PoseStamped waypoint;
            waypoint.header.frame_id = map_.header.frame_id;
            waypoint.header.stamp = ros::Time::now();
            
            gridToWorld(temp->x, temp->y, 
                       waypoint.pose.position.x, 
                       waypoint.pose.position.y);
            waypoint.pose.orientation.w = 1.0;  // 默认朝向
            
            path.push_back(waypoint);
            temp = temp->parent;
        }
        
        // 反转路径，从起点到目标
        std::reverse(path.begin(), path.end());
        ROS_INFO("Path found with %d waypoints", (int)path.size());
    } else {
        ROS_WARN("No path found");
    }
    
    // 清理内存
    while (!open_list.empty()) {
        Node* node = open_list.top();
        open_list.pop();
        delete node;
    }
    
    for (Node* node : closed_list) {
        delete node;
    }
    
    return path;
}
