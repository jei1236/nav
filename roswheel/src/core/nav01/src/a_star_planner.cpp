#include "nav01/a_star_planner.h"
#include <iostream>
#include <algorithm>

AStarPlanner::AStarPlanner(int width, int height, double res)
    : grid_width(width), grid_height(height), resolution(res) {
    obstacle_grid.resize(height, std::vector<bool>(width, false));
}

void AStarPlanner::set_obstacle_grid(const std::vector<std::vector<bool>>& grid) {
    if (grid.size() != grid_height || grid[0].size() != grid_width) {
        std::cerr << "Obstacle grid size does not match planner dimensions!" << std::endl;
        return;
    }
    obstacle_grid = grid;
}

bool AStarPlanner::is_valid(int x, int y) {
    return (x >= 0 && x < grid_width && y >= 0 && y < grid_height && !obstacle_grid[y][x]);
}

double AStarPlanner::calculate_h(int x, int y, int goal_x, int goal_y) {
    // 使用欧几里得距离作为启发式函数
    double dx = (x - goal_x) * resolution;
    double dy = (y - goal_y) * resolution;
    return std::sqrt(dx*dx + dy*dy);
}

std::vector<Node*> AStarPlanner::get_neighbors(Node* current) {
    std::vector<Node*> neighbors;
    int x = current->x;
    int y = current->y;
    
    // 8个方向的邻居
    int dirs[8][2] = {{-1, -1}, {-1, 0}, {-1, 1},
                      {0, -1},          {0, 1},
                      {1, -1},  {1, 0}, {1, 1}};
    
    for (auto& dir : dirs) {
        int nx = x + dir[0];
        int ny = y + dir[1];
        
        if (is_valid(nx, ny)) {
            Node* neighbor = new Node(nx, ny);
            // 对角线移动代价更高
            double move_cost = (dir[0] != 0 && dir[1] != 0) ? 1.414 * resolution : resolution;
            neighbor->g_cost = current->g_cost + move_cost;
            neighbors.push_back(neighbor);
        }
    }
    
    return neighbors;
}

std::pair<int, int> AStarPlanner::world_to_grid(double x, double y) {
    int grid_x = static_cast<int>(std::round(x / resolution + grid_width / 2));
    int grid_y = static_cast<int>(std::round(y / resolution + grid_height / 2));
    return {grid_x, grid_y};
}

std::pair<double, double> AStarPlanner::grid_to_world(int x, int y) {
    double world_x = (x - grid_width / 2) * resolution;
    double world_y = (y - grid_height / 2) * resolution;
    return {world_x, world_y};
}

std::vector<std::pair<double, double>> AStarPlanner::plan(
    double start_x, double start_y, double goal_x, double goal_y) {
    
    std::vector<std::pair<double, double>> path;
    
    // 将世界坐标转换为网格坐标
    auto [start_grid_x, start_grid_y] = world_to_grid(start_x, start_y);
    auto [goal_grid_x, goal_grid_y] = world_to_grid(goal_x, goal_y);
    
    // 检查起点和终点是否有效
    if (!is_valid(start_grid_x, start_grid_y)) {
        std::cerr << "Start position is invalid (obstacle or out of bounds)!" << std::endl;
        return path;
    }
    
    if (!is_valid(goal_grid_x, goal_grid_y)) {
        std::cerr << "Goal position is invalid (obstacle or out of bounds)!" << std::endl;
        return path;
    }
    
    // 初始化起点和目标点
    Node* start_node = new Node(start_grid_x, start_grid_y);
    Node* goal_node = new Node(goal_grid_x, goal_grid_y);
    
    // 开放列表（优先队列）和封闭列表
    std::priority_queue<Node*, std::vector<Node*>, CompareNode> open_list;
    std::unordered_map<int, Node*> closed_list;
    
    // 计算起点的启发式代价
    start_node->h_cost = calculate_h(start_node->x, start_node->y, goal_node->x, goal_node->y);
    open_list.push(start_node);
    
    bool found_goal = false;
    Node* current_node = nullptr;
    
    // A*主循环
    while (!open_list.empty()) {
        current_node = open_list.top();
        open_list.pop();
        
        // 检查是否到达目标
        if (current_node->x == goal_node->x && current_node->y == goal_node->y) {
            found_goal = true;
            break;
        }
        
        // 将当前节点添加到封闭列表
        int key = current_node->x * grid_width + current_node->y;
        closed_list[key] = current_node;
        
        // 获取邻居节点
        std::vector<Node*> neighbors = get_neighbors(current_node);
        
        for (Node* neighbor : neighbors) {
            int neighbor_key = neighbor->x * grid_width + neighbor->y;
            
            // 如果邻居在封闭列表中，跳过
            if (closed_list.find(neighbor_key) != closed_list.end()) {
                delete neighbor;
                continue;
            }
            
            // 计算邻居的启发式代价
            neighbor->h_cost = calculate_h(neighbor->x, neighbor->y, goal_node->x, goal_node->y);
            neighbor->parent = current_node;
            
            // 检查是否已经在开放列表中
            bool in_open_list = false;
            // 由于priority_queue不支持查找，这里简化处理，允许重复但会被closed_list过滤
            
            open_list.push(neighbor);
        }
    }
    
    // 回溯构建路径
    if (found_goal && current_node != nullptr) {
        while (current_node != nullptr) {
            auto [wx, wy] = grid_to_world(current_node->x, current_node->y);
            path.push_back({wx, wy});
            current_node = current_node->parent;
        }
        // 反转路径，从起点到终点
        std::reverse(path.begin(), path.end());
    } else {
        std::cerr << "No path found from start to goal!" << std::endl;
    }
    
    // 清理内存
    delete goal_node;
    while (!open_list.empty()) {
        Node* node = open_list.top();
        open_list.pop();
        delete node;
    }
    for (auto& pair : closed_list) {
        delete pair.second;
    }
    
    return path;
}
