#ifndef ASTAR_PLANNER_H
#define ASTAR_PLANNER_H

#include <vector>
#include <cmath>
#include <queue>
#include <algorithm>
#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/PoseStamped.h>

struct Node {
    int x, y;          // 网格坐标
    double g_cost;     // 从起点到当前节点的成本
    double h_cost;     // 从当前节点到目标的启发式成本
    Node* parent;      // 父节点指针

    Node(int x_, int y_) : x(x_), y(y_), g_cost(0), h_cost(0), parent(nullptr) {}
    
    // 总代价
    double f_cost() const { return g_cost + h_cost; }
};

// 用于优先队列的比较函数
struct CompareNode {
    bool operator()(Node* a, Node* b) {
        return a->f_cost() > b->f_cost();
    }
};

class AStarPlanner {
public:
    AStarPlanner();
    
    // 设置地图
    void setMap(const nav_msgs::OccupancyGrid::ConstPtr& map);
    
    // 规划路径
    std::vector<geometry_msgs::PoseStamped> planPath(
        const geometry_msgs::PoseStamped& start, 
        const geometry_msgs::PoseStamped& goal);
    
    // 检查节点是否在地图范围内
    bool isInsideMap(int x, int y);
    
    // 检查节点是否可通行
    bool isFree(int x, int y);

private:
    nav_msgs::OccupancyGrid map_;
    ros::NodeHandle nh_;
    
    // 启发式函数 - 欧几里得距离
    double heuristic(int x1, int y1, int x2, int y2);
    
    // 将世界坐标转换为网格坐标
    void worldToGrid(double x, double y, int& grid_x, int& grid_y);
    
    // 将网格坐标转换为世界坐标
    void gridToWorld(int grid_x, int grid_y, double& x, double& y);
    
    // 获取邻居节点
    std::vector<Node*> getNeighbors(Node* node);
};

#endif // ASTAR_PLANNER_H
