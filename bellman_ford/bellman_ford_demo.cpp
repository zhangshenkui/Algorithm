#include <algorithm>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

using namespace std;

struct Edge {
    int u;
    int v;
    int w;
};

struct BellmanFordResult {
    vector<long long> dist;
    vector<int> parent;
    bool hasNegativeCycle = false;
    vector<int> negativeCycle;
};

static void printVector(const vector<long long>& values) {
    cout << "[";
    for (size_t i = 0; i < values.size(); ++i) {
        if (i > 0) cout << ", ";
        if (values[i] == numeric_limits<long long>::max() / 4) {
            cout << "inf";
        } else {
            cout << values[i];
        }
    }
    cout << "]";
}

static vector<int> buildPath(const vector<int>& parent, int source, int target) {
    vector<int> path;
    int cur = target;

    while (cur != -1) {
        path.push_back(cur);
        if (cur == source) break;
        cur = parent[cur];
    }

    reverse(path.begin(), path.end());
    if (!path.empty() && path.front() == source) return path;
    return {};
}

static void printPath(const vector<int>& path, long long distance) {
    if (path.empty()) {
        cout << "不可达";
        return;
    }
    for (size_t i = 0; i < path.size(); ++i) {
        if (i > 0) cout << " -> ";
        cout << path[i];
    }
    cout << "，总代价 = " << distance;
}

static BellmanFordResult bellmanFord(int n,
                                     const vector<Edge>& edges,
                                     int source,
                                     bool verbose = true) {
    const long long INF = numeric_limits<long long>::max() / 4;

    BellmanFordResult result;
    result.dist.assign(n, INF);
    result.parent.assign(n, -1);
    result.dist[source] = 0;

    if (verbose) {
        cout << "节点数 n = " << n << "，源点 source = " << source << "\n";
        cout << "初始距离：";
        printVector(result.dist);
        cout << "\n";
    }

    // Bellman-Ford 核心：最多进行 n - 1 轮松弛
    for (int pass = 1; pass <= n - 1; ++pass) {
        bool changed = false;

        if (verbose) cout << "\n【第 " << pass << " 轮松弛】\n";

        for (const Edge& edge : edges) {
            if (result.dist[edge.u] == INF) continue;

            long long newDist = result.dist[edge.u] + edge.w;
            if (result.dist[edge.v] > newDist) {
                long long oldDist = result.dist[edge.v];
                result.dist[edge.v] = newDist;
                result.parent[edge.v] = edge.u;
                changed = true;

                if (verbose) {
                    cout << "  " << edge.u << " -> " << edge.v
                         << " (w=" << edge.w << ")：";
                    if (oldDist == INF) {
                        cout << "inf";
                    } else {
                        cout << oldDist;
                    }
                    cout << " -> " << newDist
                         << "，父节点改为 " << edge.u << "\n";
                }
            }
        }

        if (verbose) {
            cout << "  本轮结束距离：";
            printVector(result.dist);
            cout << "\n";
        }

        if (!changed) {
            if (verbose) cout << "  本轮没有更新，提前结束。\n";
            break;
        }
    }

    // 第 n 轮检测：如果还能松弛，说明存在从源点可达的负环
    vector<long long> detectDist = result.dist;
    vector<int> detectParent = result.parent;
    int lastRelaxedNode = -1;

    if (verbose) cout << "\n【负环检测：第 " << n << " 轮】\n";

    for (const Edge& edge : edges) {
        if (detectDist[edge.u] == INF) continue;

        if (detectDist[edge.v] > detectDist[edge.u] + edge.w) {
            detectDist[edge.v] = detectDist[edge.u] + edge.w;
            detectParent[edge.v] = edge.u;
            lastRelaxedNode = edge.v;

            if (verbose) {
                cout << "  仍可松弛：" << edge.u << " -> " << edge.v
                     << "，距离从 " << result.dist[edge.v]
                     << " 降到 " << detectDist[edge.v] << "\n";
            }
        }
    }

    if (lastRelaxedNode != -1) {
        result.hasNegativeCycle = true;

        // 从最后被松弛的节点沿 parent 走 n 步，进入负环
        int cur = lastRelaxedNode;
        for (int i = 0; i < n; ++i) {
            if (detectParent[cur] == -1) break;
            cur = detectParent[cur];
        }

        int cycleStart = cur;
        vector<int> cycle;
        for (int i = 0; i <= n; ++i) {
            cycle.push_back(cur);
            cur = detectParent[cur];
            if (cur == cycleStart) break;
        }

        reverse(cycle.begin(), cycle.end());
        cycle.push_back(cycle.front());
        result.negativeCycle = cycle;
    }

    return result;
}

static vector<Edge> makeEdges(bool addNegativeCycle) {
    // 节点编号：0=start, 1, 2, 3, 4
    // 包含负权边 1 -> 2(-3)、3 -> 4(-2)，但下面这组基本边没有负环。
    vector<Edge> edges = {
        {0, 1, 5},
        {0, 2, 4},
        {1, 2, -3},
        {1, 3, 2},
        {2, 3, 4},
        {2, 4, 1},
        {3, 4, -2},
        {4, 3, 3},
    };

    if (addNegativeCycle) {
        // 增加 4 -> 0(-8)，产生负环：0 -> 2 -> 4 -> 0，权值和 -3
        edges.push_back({4, 0, -8});
    }
    return edges;
}

static void runDemo(const string& title, bool addNegativeCycle) {
    cout << "\n============================================================\n";
    cout << title << "\n";
    cout << "============================================================\n";

    vector<Edge> edges = makeEdges(addNegativeCycle);
    cout << "边列表：\n";
    for (const Edge& edge : edges) {
        cout << "  " << edge.u << " -> " << edge.v
             << "，权重 " << edge.w << "\n";
    }

    BellmanFordResult result = bellmanFord(5, edges, 0, true);

    cout << "\n------------------------------------------------------------\n";
    if (result.hasNegativeCycle) {
        cout << "检测结果：存在从源点可达的负权环，最短路径无定义。\n";
        cout << "负权环：";
        for (size_t i = 0; i < result.negativeCycle.size(); ++i) {
            if (i > 0) cout << " -> ";
            cout << result.negativeCycle[i];
        }
        cout << "\n";
    } else {
        cout << "检测结果：没有负权环。\n";
        cout << "最终距离：";
        printVector(result.dist);
        cout << "\n最终父节点：[";
        for (size_t i = 0; i < result.parent.size(); ++i) {
            if (i > 0) cout << ", ";
            cout << result.parent[i];
        }
        cout << "]\n\n最短路径：\n";

        for (int target = 0; target < 5; ++target) {
            cout << "  0 -> " << target << "：";
            printPath(buildPath(result.parent, 0, target), result.dist[target]);
            cout << "\n";
        }
    }
}

int main() {
    runDemo("示例一：有负权边，但没有负环", false);
    runDemo("示例二：有负权边，并且有负环", true);
    return 0;
}
