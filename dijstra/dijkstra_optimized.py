from heapq import heappop, heappush

INF = float("inf")

graph = {
    "start": {"c": 3, "e": 4},
    "b": {"end": 12, "c": 10, "f": 7},
    "c": {"b": 10, "start": 3, "e": 5, "f": 6},
    "e": {"c": 5, "start": 4, "f": 2, "g": 8},
    "f": {"end": 16, "b": 7, "c": 6, "e": 2, "g": 9},
    "g": {"end": 14, "e": 8, "f": 9},
    "end": {"b": 12, "f": 16, "g": 14},
}


def dijkstra(graph, start):
    """返回：最短距离 costs、父节点 parents、节点处理顺序 processed"""
    if start not in graph:
        raise ValueError(f"起始节点 {start!r} 不在图中")

    # 1. 自动初始化所有节点，不再手写 costs / parents
    costs = {node: INF for node in graph}
    parents = {node: None for node in graph}
    costs[start] = 0

    # 2. 最小堆：(当前距离, 节点)，用于快速取出当前距离最小的节点
    heap = [(0, start)]
    finalized = set()
    processed = []
    step = 0

    print("=" * 60)
    print(f"初始状态：起点 = {start}")
    print(f"初始距离：{costs}")
    print(f"初始父节点：{parents}\n")

    while heap:
        current_cost, node = heappop(heap)

        # 跳过已经处理过的节点，或过期堆项
        if node in finalized or current_cost > costs[node]:
            continue

        finalized.add(node)
        processed.append(node)
        step += 1

        print(f"【第 {step} 步】取出节点 {node}，当前最短距离 = {current_cost}")

        updated = []
        for neighbor, weight in graph[node].items():
            if neighbor in finalized:
                continue

            new_cost = current_cost + weight
            if new_cost < costs[neighbor]:
                old_cost = costs[neighbor]
                costs[neighbor] = new_cost
                parents[neighbor] = node
                heappush(heap, (new_cost, neighbor))
                updated.append(
                    f"{neighbor}: {old_cost} -> {new_cost}，父节点改为 {node}"
                )

        if updated:
            print("  松弛更新：")
            for item in updated:
                print(f"    - {item}")
        else:
            print("  松弛更新：无")

        print(f"  当前距离表：{costs}")
        print(f"  当前父节点：{parents}\n")

    return costs, parents, processed


def reconstruct_path(parents, start, target):
    """根据 parents 回溯 start -> target 的路径"""
    path = []
    cur = target

    while cur is not None:
        path.append(cur)
        if cur == start:
            break
        cur = parents[cur]

    path.reverse()

    # 如果回溯不到起点，说明不可达
    if path and path[0] == start:
        return path
    return []


def print_summary(costs, parents, processed, start):
    print("=" * 60)
    print("最终节点处理顺序：")
    print("  " + " -> ".join(processed))

    print("\n最终最短距离：")
    for node in processed:
        print(f"  {start} -> {node}: {costs[node]}")

    print("\n最终最短路径：")
    for node in processed:
        path = reconstruct_path(parents, start, node)
        print(f"  {start} -> {node}: {' -> '.join(path)}，总代价 = {costs[node]}")

    unreachable = [node for node in costs if node not in processed]
    if unreachable:
        print("\n不可达节点：" + ", ".join(unreachable))


if __name__ == "__main__":
    costs, parents, processed = dijkstra(graph, "start")
    print_summary(costs, parents, processed, "start")
