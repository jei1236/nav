#ifndef ASTAR_PLANNER_H
#define ASTAR_PLANNER_H

#include <vector>
#include <cmath>
#include <queue>
#include <unordered_map>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

struct Node {
    int x;          // 网格x坐标
    int y;          // 网格y坐标
    double g_cost;  // 起点到当前节点的代价
    double h_cost;  // 当前节点到目标的启发式代价
    Node* parent;   // 父节点指针

    Node(int x_, int y_) : x(x_), y(y_), g_cost(0), h_cost(0), parent(nullptr) {}

    // 总代价
    double f_cost() const {
        return g_cost + h_cost;
    }
};

// 用于优先队列的比较函数
struct CompareNode {
    bool operator()(Node* a, Node* b) {
        return a->f_cost() > b->f_cost();
    }
};

class AStarPlanner {
private:
    // 网格地图参数
    int grid_width;
    int grid_height;
    double resolution;  // 网格分辨率(m)
    std::vector<std::vector<bool>> obstacle_grid;

    // 检查节点是否有效（在地图范围内且不是障碍物）
    bool is_valid(int x, int y);
    
    // 计算启发式代价（欧几里得距离）
    double calculate_h(int x, int y, int goal_x, int goal_y);
    
    // 获取邻居节点
    std::vector<Node*> get_neighbors(Node* current);

public:
    AStarPlanner(int width, int height, double res);
    
    // 设置障碍物网格
    void set_obstacle_grid(const std::vector<std::vector<bool>>& grid);
    
    // 世界坐标转网格坐标
    std::pair<int, int> world_to_grid(double x, double y);
    
    // 网格坐标转世界坐标
    std::pair<double, double> grid_to_world(int x, int y);
    
    // A*算法主函数，返回路径点（世界坐标）
    std::vector<std::pair<double, double>> plan(
        double start_x, double start_y, 
        double goal_x, double goal_y);
};

#endif // ASTAR_PLANNER_H
