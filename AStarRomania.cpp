#include <iostream>
#include <vector>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <string>
#include <algorithm>
#include <limits>

using namespace std;

// 定义图的边结构：存储相邻城市和距离
struct Edge {
    string to;
    int distance;
    Edge(string t, int d) : to(t), distance(d) {}
};

// 定义A*算法的节点结构
struct AStarNode {
    string city;    // 当前城市
    int g;          // 从起点到当前节点的实际代价
    int h;          // 从当前节点到终点的启发式估计代价（直线距离）
    int f;          // 综合代价 f = g + h
    string parent;  // 父节点，用于回溯路径

    AStarNode(string c, int g_val, int h_val, string p = "")
        : city(c), g(g_val), h(h_val), f(g_val + h_val), parent(p) {
    }

    // 重载<运算符，实现优先队列的小顶堆（按f值从小到大排序）
    bool operator<(const AStarNode& other) const {
        return f > other.f;
    }
};

// 罗马尼亚地图数据：城市间的实际道路距离
unordered_map<string, vector<Edge>> romania_map = {
    {"Arad", {{"Zerind", 75}, {"Sibiu", 140}, {"Timisoara", 118}}},
    {"Zerind", {{"Arad", 75}, {"Oradea", 71}}},
    {"Oradea", {{"Zerind", 71}, {"Sibiu", 151}}},
    {"Sibiu", {{"Arad", 140}, {"Oradea", 151}, {"Fagaras", 99}, {"Rimnicu Vilcea", 80}}},
    {"Timisoara", {{"Arad", 118}, {"Lugoj", 111}}},
    {"Lugoj", {{"Timisoara", 111}, {"Mehadia", 70}}},
    {"Mehadia", {{"Lugoj", 70}, {"Drobeta", 75}}},
    {"Drobeta", {{"Mehadia", 75}, {"Craiova", 120}}},
    {"Craiova", {{"Drobeta", 120}, {"Rimnicu Vilcea", 146}, {"Pitesti", 138}}},
    {"Rimnicu Vilcea", {{"Sibiu", 80}, {"Craiova", 146}, {"Pitesti", 97}}},
    {"Fagaras", {{"Sibiu", 99}, {"Bucharest", 211}}},
    {"Pitesti", {{"Rimnicu Vilcea", 97}, {"Craiova", 138}, {"Bucharest", 101}}},
    {"Bucharest", {{"Fagaras", 211}, {"Pitesti", 101}, {"Giurgiu", 90}, {"Urziceni", 85}}},
    {"Giurgiu", {{"Bucharest", 90}}},
    {"Urziceni", {{"Bucharest", 85}, {"Vaslui", 142}, {"Hirsova", 98}}},
    {"Hirsova", {{"Urziceni", 98}, {"Eforie", 86}}},
    {"Eforie", {{"Hirsova", 86}}},
    {"Vaslui", {{"Urziceni", 142}, {"Iasi", 92}}},
    {"Iasi", {{"Vaslui", 92}, {"Neamt", 87}}},
    {"Neamt", {{"Iasi", 87}}}
};

// 启发函数h(n)：每个城市到终点Bucharest的直线距离（题目给定）
unordered_map<string, int> heuristic = {
    {"Arad", 366}, {"Bucharest", 0}, {"Craiova", 160}, {"Dobreta", 242},
    {"Eforie", 161}, {"Fagaras", 178}, {"Giurgiu", 77}, {"Hirsova", 151},
    {"Iasi", 226}, {"Lugoj", 244}, {"Mehadia", 241}, {"Neamt", 234},
    {"Oradea", 380}, {"Pitesti", 98}, {"Rimnicu Vilcea", 193}, {"Sibiu", 253},
    {"Timisoara", 329}, {"Urziceni", 80}, {"Vaslui", 199}, {"Zerind", 374}
};

// A*算法核心实现
pair<vector<string>, int> a_star_search(const string& start, const string& goal) {
    // 优先队列（小顶堆）：存储待探索的节点，按f值排序
    priority_queue<AStarNode> open_set;
    // 已访问集合：避免重复处理节点
    unordered_set<string> closed_set;
    // g_score：记录每个节点的最小实际代价
    unordered_map<string, int> g_score;
    // parent：记录每个节点的父节点，用于回溯路径
    unordered_map<string, string> parent;

    // 初始化所有节点的g值为无穷大
    for (const auto& pair : romania_map) {
        g_score[pair.first] = numeric_limits<int>::max();
    }
    // 起点的实际代价为0
    g_score[start] = 0;

    // 将起点加入优先队列
    open_set.emplace(start, 0, heuristic[start]);

    while (!open_set.empty()) {
        // 取出f值最小的节点（当前最优节点）
        AStarNode current = open_set.top();
        open_set.pop();

        // 终止条件：到达终点，回溯路径
        if (current.city == goal) {
            vector<string> path;
            string city = goal;
            while (city != start) {
                path.push_back(city);
                city = parent[city];
            }
            path.push_back(start);
            reverse(path.begin(), path.end());
            return { path, current.g };
        }

        // 节点已访问，跳过
        if (closed_set.find(current.city) != closed_set.end()) {
            continue;
        }
        closed_set.insert(current.city);

        // 遍历当前节点的所有邻居
        for (const Edge& edge : romania_map[current.city]) {
            string neighbor = edge.to;
            int tentative_g = current.g + edge.distance;

            // 找到更优路径，更新节点信息
            if (tentative_g < g_score[neighbor]) {
                g_score[neighbor] = tentative_g;
                parent[neighbor] = current.city;
                open_set.emplace(neighbor, tentative_g, heuristic[neighbor]);
            }
        }
    }

    // 未找到路径
    return { {}, -1 };
}

int main() {
    // 题目给定：起点Arad，终点Bucharest
    string start = "Arad";
    string goal = "Bucharest";

    cout << "===== A*算法求解罗马尼亚地图最短路径问题 =====" << endl;
    cout << "起点城市：" << start << endl;
    cout << "终点城市：" << goal << endl << endl;

    // 执行A*算法
    auto result = a_star_search(start, goal);
    vector<string> path = result.first;
    int total_distance = result.second;

    // 输出结果
    if (total_distance == -1) {
        cout << "错误：未找到从" << start << "到" << goal << "的有效路径！" << endl;
    }
    else {
        cout << "✅ 最短路径结果：" << endl;
        for (size_t i = 0; i < path.size(); ++i) {
            if (i > 0) cout << " → ";
            cout << path[i];
        }
        cout << endl << endl;
        cout << "📏 路径总距离：" << total_distance << " km" << endl;
    }

    system("pause"); // 防止程序运行后直接闪退
    return 0;
}
