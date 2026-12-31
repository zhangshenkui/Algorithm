clc;

% 动画开关：桌面运行时默认打开；批处理测试时可提前设为 false。
global BELLMAN_FORD_ANIMATE BELLMAN_FORD_DELAY
if isempty(BELLMAN_FORD_ANIMATE)
    BELLMAN_FORD_ANIMATE = true;
end
if isempty(BELLMAN_FORD_DELAY)
    BELLMAN_FORD_DELAY = 0.35;
end

% 节点编号与 C++ 示例一致：0, 1, 2, 3, 4
% edges 每行格式为 [起点 终点 权重]，节点编号从 0 开始。
baseEdges = [
    0, 1,  5;
    0, 2,  4;
    1, 2, -3;
    1, 3,  2;
    2, 3,  4;
    2, 4,  1;
    3, 4, -2;
    4, 3,  3;
];

negativeCycleEdges = [baseEdges; 4, 0, -8];

% 节点在界面中的坐标，行号对应节点 0、1、2、3、4。
nodePositions = [
    1.0, 2.2;
    2.6, 3.4;
    3.4, 2.0;
    5.0, 3.2;
    6.2, 1.2;
];

fprintf('============================================================\n');
fprintf('示例一：有负权边，但没有负环\n');
fprintf('============================================================\n');
printEdges(baseEdges);
result1 = bellmanFordDemo(5, baseEdges, 0, nodePositions, BELLMAN_FORD_ANIMATE);
printResult(result1, 0);

if BELLMAN_FORD_ANIMATE
    pause(1.0);
    close(findall(0, 'Type', 'figure', 'Name', 'Bellman-Ford 搜索过程'));
end

fprintf('\n============================================================\n');
fprintf('示例二：有负权边，并且有负环\n');
fprintf('============================================================\n');
printEdges(negativeCycleEdges);
result2 = bellmanFordDemo(5, negativeCycleEdges, 0, nodePositions, BELLMAN_FORD_ANIMATE);
printResult(result2, 0);

function result = bellmanFordDemo(n, edges, source, positions, animate)
%BELLMANFORDDEMO Bellman-Ford 详细演示 + 有向图动画
%   edges 为 m×3 矩阵，每行 [u, v, w]，节点编号从 0 开始。
%   positions 为 n×2 节点坐标矩阵。
%   animate 为 true 时绘制动态有向图。

    INF = Inf;

    result.dist = repmat(INF, 1, n);
    result.parent = repmat(-1, 1, n);
    result.dist(source + 1) = 0;
    result.hasNegativeCycle = false;
    result.negativeCycle = [];

    if animate
        [figHandle, axGraph, axInfo] = createGraphFigure(positions, n);
        drawGraphState(figHandle, axGraph, axInfo, edges, positions, ...
            result.dist, result.parent, 0, 0, false, []);
    end

    fprintf('节点数 n = %d，源点 source = %d\n', n, source);
    fprintf('初始距离：');
    printVector(result.dist);

    % 最多进行 n - 1 轮松弛
    for pass = 1:n - 1
        changed = false;
        fprintf('\n【第 %d 轮松弛】\n', pass);

        for k = 1:size(edges, 1)
            u = edges(k, 1);
            v = edges(k, 2);
            w = edges(k, 3);
            ui = u + 1;
            vi = v + 1;
            relaxed = false;

            if result.dist(ui) < INF && result.dist(vi) > result.dist(ui) + w
                oldDist = result.dist(vi);
                newDist = result.dist(ui) + w;
                result.dist(vi) = newDist;
                result.parent(vi) = u;
                changed = true;
                relaxed = true;

                fprintf('  %d -> %d (w=%d)：', u, v, w);
                if oldDist == INF
                    fprintf('inf');
                else
                    fprintf('%d', oldDist);
                end
                fprintf(' -> %d，父节点改为 %d\n', newDist, u);
            end

            if animate
                drawGraphState(figHandle, axGraph, axInfo, edges, positions, ...
                    result.dist, result.parent, pass, k, relaxed, []);
            end
        end

        fprintf('  本轮结束距离：');
        printVector(result.dist);

        if ~changed
            fprintf('  本轮没有更新，提前结束。\n');
            break;
        end
    end

    % 第 n 轮检测：如果还能松弛，说明存在从源点可达的负环。
    detectDist = result.dist;
    detectParent = result.parent;
    lastRelaxedNode = -1;

    fprintf('\n【负环检测：第 %d 轮】\n', n);
    for k = 1:size(edges, 1)
        u = edges(k, 1);
        v = edges(k, 2);
        w = edges(k, 3);
        ui = u + 1;
        vi = v + 1;
        relaxed = false;

        if detectDist(ui) < INF && detectDist(vi) > detectDist(ui) + w
            detectDist(vi) = detectDist(ui) + w;
            detectParent(vi) = u;
            lastRelaxedNode = v;
            relaxed = true;

            fprintf('  仍可松弛：%d -> %d，距离从 %d 降到 %d\n', ...
                u, v, result.dist(vi), detectDist(vi));
        end

        if animate
            drawGraphState(figHandle, axGraph, axInfo, edges, positions, ...
                result.dist, result.parent, n, k, relaxed, []);
        end
    end

    if lastRelaxedNode ~= -1
        result.hasNegativeCycle = true;

        % 从最后被松弛的节点沿 parent 走 n 步，进入负环。
        cur = lastRelaxedNode;
        for i = 1:n
            if detectParent(cur + 1) == -1
                break;
            end
            cur = detectParent(cur + 1);
        end

        cycleStart = cur;
        cycleNodes = [];
        for i = 1:n + 1
            cycleNodes(end + 1) = cur;
            if detectParent(cur + 1) == -1
                break;
            end
            cur = detectParent(cur + 1);
            if cur == cycleStart
                break;
            end
        end

        cycleNodes = fliplr(cycleNodes);
        result.negativeCycle = [cycleNodes, cycleNodes(1)];

        if animate
            negativeNodes = unique(result.negativeCycle(1:end - 1));
            drawGraphState(figHandle, axGraph, axInfo, edges, positions, ...
                result.dist, result.parent, n, 0, false, negativeNodes);
        end
    elseif animate
        drawGraphState(figHandle, axGraph, axInfo, edges, positions, ...
            result.dist, result.parent, n, 0, false, []);
    end
end

function [fig, axGraph, axInfo] = createGraphFigure(positions, n)
    fig = figure( ...
        'Name', 'Bellman-Ford 搜索过程', ...
        'Color', 'w', ...
        'Position', [100, 100, 1200, 700]);

    axGraph = axes('Parent', fig, 'Position', [0.04, 0.08, 0.66, 0.86]);
    axInfo = axes('Parent', fig, 'Position', [0.73, 0.08, 0.25, 0.86]);

    set(axGraph, 'XColor', 'none', 'YColor', 'none');
    set(axInfo, 'XColor', 'none', 'YColor', 'none');
    hold(axGraph, 'on');
    axis(axGraph, 'off');
    axis(axInfo, 'off');
    xlim(axInfo, [0, 1]);
    ylim(axInfo, [0, 1]);

    xs = positions(:, 1);
    ys = positions(:, 2);
    axis(axGraph, 'equal');
    xlim(axGraph, [min(xs) - 0.8, max(xs) + 0.8]);
    ylim(axGraph, [min(ys) - 0.8, max(ys) + 0.8]);
end

function drawGraphState(fig, axGraph, axInfo, edges, positions, ...
                        dist, parent, pass, edgeIdx, relaxed, negativeCycleNodes)
% DRAWGRAPHSTATE 绘制当前搜索状态。
%   edgeIdx = 0 表示当前没有扫描边；
%   relaxed = true 表示当前边发生了松弛。

    global BELLMAN_FORD_DELAY
    n = numel(dist);

    cla(axGraph);
    hold(axGraph, 'on');

    % 先画边和箭头
    for k = 1:size(edges, 1)
        u = edges(k, 1) + 1;
        v = edges(k, 2) + 1;
        p1 = positions(u, :);
        p2 = positions(v, :);
        vec = p2 - p1;
        unit = vec / norm(vec);

        nodeRadius = 0.28;
        startPoint = p1 + nodeRadius * unit;
        endPoint = p2 - nodeRadius * unit;

        if k == edgeIdx
            if relaxed
                edgeColor = [0.86, 0.10, 0.10];   % 红色：发生松弛
            else
                edgeColor = [0.95, 0.55, 0.10];   % 橙色：正在扫描
            end
            lineWidth = 3.0;
        else
            edgeColor = [0.55, 0.60, 0.68];
            lineWidth = 1.2;
        end

        plot(axGraph, [startPoint(1), endPoint(1)], ...
            [startPoint(2), endPoint(2)], ...
            'Color', edgeColor, 'LineWidth', lineWidth);
        drawArrowhead(axGraph, endPoint, unit, edgeColor, lineWidth);

        % 边权标签
        perpendicular = [-unit(2), unit(1)];
        labelPos = (startPoint + endPoint) / 2 + 0.12 * perpendicular;
        text(axGraph, labelPos(1), labelPos(2), sprintf('%d', edges(k, 3)), ...
            'FontSize', 9, ...
            'Color', [0.25, 0.28, 0.32], ...
            'HorizontalAlignment', 'center', ...
            'BackgroundColor', 'w');
    end

    % 再画节点
    for node = 0:n - 1
        idx = node + 1;
        pos = positions(idx, :);

        nodeColor = [0.82, 0.90, 1.00];          % 未获得有限距离
        if dist(idx) < Inf
            nodeColor = [0.72, 0.88, 0.72];      % 已获得有限距离
        end
        if node == 0
            nodeColor = [0.45, 0.75, 0.50];      % 源点
        end
        if edgeIdx > 0 && edges(edgeIdx, 2) == node
            nodeColor = [1.00, 0.72, 0.25];      % 当前边的终点
        end
        if ismember(node, negativeCycleNodes)
            nodeColor = [0.95, 0.35, 0.35];      % 负环节点
        end

        rectangle('Parent', axGraph, ...
            'Position', [pos(1) - 0.26, pos(2) - 0.26, 0.52, 0.52], ...
            'Curvature', [1, 1], ...
            'FaceColor', nodeColor, ...
            'EdgeColor', [0.20, 0.25, 0.30], ...
            'LineWidth', 1.5);

        if isinf(dist(idx))
            distText = 'inf';
        else
            distText = sprintf('%d', dist(idx));
        end
        text(axGraph, pos(1), pos(2), ...
            sprintf('%d\nd=%s', node, distText), ...
            'FontSize', 10, ...
            'FontWeight', 'bold', ...
            'HorizontalAlignment', 'center', ...
            'VerticalAlignment', 'middle', ...
            'Color', [0.08, 0.08, 0.08]);
    end

    xs = positions(:, 1);
    ys = positions(:, 2);
    axis(axGraph, 'equal');
    xlim(axGraph, [min(xs) - 0.8, max(xs) + 0.8]);
    ylim(axGraph, [min(ys) - 0.8, max(ys) + 0.8]);
    axis(axGraph, 'off');

    % 右侧信息面板
    cla(axInfo);
    text(axInfo, 0.02, 0.96, 'Bellman-Ford 搜索过程', ...
        'FontSize', 16, 'FontWeight', 'bold');

    if pass == 0
        passText = '初始化';
    else
        passText = sprintf('第 %d 轮', pass);
    end
    text(axInfo, 0.02, 0.89, passText, ...
        'FontSize', 13, 'FontWeight', 'bold');

    if edgeIdx > 0
        currentEdge = edges(edgeIdx, :);
        if relaxed
            statusText = '发生松弛';
        else
            statusText = '未更新';
        end
        edgeText = sprintf('当前边：%d -> %d\n权重：%d\n结果：%s', ...
            currentEdge(1), currentEdge(2), currentEdge(3), statusText);
    else
        edgeText = '当前边：无';
    end
    text(axInfo, 0.02, 0.82, edgeText, ...
        'FontSize', 11, 'VerticalAlignment', 'top');

    text(axInfo, 0.02, 0.70, '节点状态：', ...
        'FontSize', 12, 'FontWeight', 'bold');
    for node = 0:n - 1
        idx = node + 1;
        if isinf(dist(idx))
            distText = 'inf';
        else
            distText = sprintf('%d', dist(idx));
        end
        statusLine = sprintf('节点 %d: dist=%-4s parent=%d', ...
            node, distText, parent(idx));
        text(axInfo, 0.02, 0.64 - node * 0.07, statusLine, ...
            'FontName', 'Consolas', 'FontSize', 11);
    end

    text(axInfo, 0.02, 0.22, ...
        sprintf('颜色说明：\n红色边：发生松弛\n橙色边：正在扫描\n绿色节点：已有有限距离\n红色节点：负环节点'), ...
        'FontSize', 10, ...
        'VerticalAlignment', 'top');

    drawnow;
    if BELLMAN_FORD_DELAY > 0
        pause(BELLMAN_FORD_DELAY);
    end
end

function drawArrowhead(ax, tip, unit, color, lineWidth)
    arrowLength = 0.14;
    arrowWidth = 0.08;
    base = tip - arrowLength * unit;
    perpendicular = [-unit(2), unit(1)];

    triangle = [
        tip;
        base + arrowWidth * perpendicular;
        base - arrowWidth * perpendicular;
    ];

    patch('Parent', ax, ...
        'XData', triangle(:, 1), ...
        'YData', triangle(:, 2), ...
        'FaceColor', color, ...
        'EdgeColor', color, ...
        'LineWidth', lineWidth);
end

function printResult(result, source)
    n = numel(result.dist);

    fprintf('\n------------------------------------------------------------\n');
    if result.hasNegativeCycle
        fprintf('检测结果：存在从源点可达的负权环，最短路径无定义。\n');
        fprintf('负权环：');
        for i = 1:numel(result.negativeCycle)
            if i > 1
                fprintf(' -> ');
            end
            fprintf('%d', result.negativeCycle(i));
        end
        fprintf('\n');
    else
        fprintf('检测结果：没有负权环。\n');
        fprintf('最终距离：');
        printVector(result.dist);

        fprintf('最终父节点：[');
        for i = 1:n
            if i > 1
                fprintf(', ');
            end
            fprintf('%d', result.parent(i));
        end
        fprintf(']\n\n最短路径：\n');

        for target = 0:n - 1
            path = buildPath(result.parent, source, target);
            fprintf('  %d -> %d：', source, target);
            printPath(path, result.dist(target + 1));
        end
    end
end

function path = buildPath(parent, source, target)
    path = [];
    cur = target;

    while cur ~= -1
        path(end + 1) = cur;
        if cur == source
            break;
        end
        cur = parent(cur + 1);
    end

    path = fliplr(path);
    if isempty(path) || path(1) ~= source
        path = [];
    end
end

function printPath(path, distance)
    if isempty(path)
        fprintf('不可达\n');
        return;
    end

    for i = 1:numel(path)
        if i > 1
            fprintf(' -> ');
        end
        fprintf('%d', path(i));
    end
    fprintf('，总代价 = %d\n', distance);
end

function printVector(values)
    fprintf('[');
    for i = 1:numel(values)
        if i > 1
            fprintf(', ');
        end
        if isinf(values(i))
            fprintf('inf');
        else
            fprintf('%d', values(i));
        end
    end
    fprintf(']\n');
end

function printEdges(edges)
    fprintf('边列表：\n');
    for k = 1:size(edges, 1)
        fprintf('  %d -> %d，权重 %d\n', edges(k, 1), edges(k, 2), edges(k, 3));
    end
end
