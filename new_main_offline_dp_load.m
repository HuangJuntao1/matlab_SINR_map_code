%% 离线网联无人机切换策略优化
% 基于动态规划的基站关联优化
% 直接使用预计算的SINR地图数据，避免重复计算

clear; clc; close all;

%% 1. 加载预计算的SINR地图数据
fprintf('=== 离线网联无人机切换策略优化 ===\n');
fprintf('正在加载存储的SINR地图数据...\n');

% 加载数据
SINR_data_struct = load_SINR_maps_data();

% 从数据结构中提取变量
SINR_maps_all = SINR_data_struct.SINR_maps_all;
GBS_positions = SINR_data_struct.GBS_positions;
loading_factors = SINR_data_struct.loading_factors;
height_range = SINR_data_struct.height_range;
delta_D = SINR_data_struct.delta_D;
D = SINR_data_struct.D;
L = SINR_data_struct.L;
M = SINR_data_struct.M;
obstacles = SINR_data_struct.obstacles;

fprintf('SINR地图数据加载完成！\n');

%% 2. 系统参数设置
fprintf('正在设置系统参数...\n');

% 切换策略参数
omega = 8.0;           % 切换惩罚权重
gamma_min_dB = 0;      % 最小SINR阈值 (dB)
gamma_min_linear = 10^(gamma_min_dB/10);

H_G = 15;

% 无人机轨迹参数
V = 10;                % 无人机速度 (m/s)
dt = 1;                % 时隙长度 (s)

% 无人机轨迹生成（包含高度变化）
U0 = [50, 50, 120];    % 起始位置（高度90m）
UF = [950, 950, 90];  % 终点位置（高度120m）



% 生成轨迹
trajectory_struct = load('trajectory_01_173', 'trajectory');
trajectory = trajectory_struct.trajectory;
T = 173;

% 绘制轨迹
plot_trajectory_3d(trajectory, U0, UF, dt);
% 保存到工作区
assignin('base', 'constrained_trajectory', trajectory);

fprintf('系统参数设置完成\n');

%% 4. 从预计算地图中提取SINR数据
fprintf('正在为无人机轨迹提取SINR数据...\n');

SINR_data = extract_SINR_from_maps(trajectory, SINR_maps_all, height_range, delta_D, D);

%% 5. 动态规划算法（保持不变，但使用提取的SINR数据）
fprintf('正在使用动态规划求解最优切换策略...\n');

% 动态规划表
dp = -inf(T, M);
prev = zeros(T, M);
feasible = false(T, M);

% 初始化第一时隙
for m = 1:M
    if 10^(SINR_data(1, m)/10) >= gamma_min_linear
        dp(1, m) = SINR_data(1, m);
        feasible(1, m) = true;
        prev(1, m) = m;     % 第一时隙的前驱是自己
    end
end

% 检查第一时隙是否有可行解
if ~any(feasible(1, :))
    error('第一时隙没有可行的基站选择！请检查SINR阈值设置。');
end

% 动态规划主循环
for t = 2:T
    for m_current = 1:M
        % 检查SINR约束
        current_SINR_linear = 10^(SINR_data(t, m_current)/10);
        if current_SINR_linear < gamma_min_linear
            continue;
        end
        
        best_prev_value = -inf;
        best_prev_bs = 0;
        
        for m_prev = 1:M
            if ~feasible(t-1, m_prev)
                continue;
            end
            
            % 计算切换惩罚
            handover_penalty = (m_current ~= m_prev) * omega;
            
            % 计算累计奖励
            total_reward = dp(t-1, m_prev) + SINR_data(t, m_current) - handover_penalty;
            
            if total_reward > best_prev_value
                best_prev_value = total_reward;
                best_prev_bs = m_prev;
            end
        end
        
        if best_prev_value > -inf && best_prev_bs >= 1 && best_prev_bs <= M
            dp(t, m_current) = best_prev_value;
            prev(t, m_current) = best_prev_bs;
            feasible(t, m_current) = true;
        end
    end
    
    % 检查当前时隙是否有可行解
    if ~any(feasible(t, :))
        warning('时隙 %d 没有可行的基站选择！', t);
    end
end

% 回溯找到最优路径
optimal_association = zeros(T, 1);

% 找到最后时隙的最优状态
[~, last_bs] = max(dp(T, :));
if last_bs < 1 || last_bs > M
    error('无法找到有效的最终状态！');
end
optimal_association(T) = last_bs;

% 安全回溯
for t = T-1:-1:1
    current_bs = optimal_association(t+1);
    if current_bs < 1 || current_bs > M
        error('在时隙 %d 回溯时遇到无效基站索引 %d', t+1, current_bs);
    end
    
    prev_bs = prev(t+1, current_bs);
    if prev_bs < 1 || prev_bs > M
        % 如果前驱无效，选择当前时隙中dp值最大的可行基站
        [~, best_bs] = max(dp(t, :));
        if best_bs >= 1 && best_bs <= M && feasible(t, best_bs)
            optimal_association(t) = best_bs;
            warning('在时隙 %d 使用备用策略选择基站 %d', t, best_bs);
        else
            error('在时隙 %d 无法找到可行的基站选择！', t);
        end
    else
        optimal_association(t) = prev_bs;
    end
end

fprintf('动态规划求解完成\n');

%% 6. 结果分析和可视化（保持不变）
fprintf('正在分析结果...\n');

% 计算性能指标
total_SINR = 0;
total_handovers = 0;
min_SINR = inf;
violation_count = 0;

for t = 1:T
    current_SINR = SINR_data(t, optimal_association(t));
    total_SINR = total_SINR + current_SINR;
    min_SINR = min(min_SINR, current_SINR);
    
    if current_SINR < gamma_min_dB
        violation_count = violation_count + 1;
    end
    
    if t > 1 && optimal_association(t) ~= optimal_association(t-1)
        total_handovers = total_handovers + 1;
    end
end

average_SINR = total_SINR / T;

% 计算最终目标函数值
final_objective = 0;
for t = 1:T
    if t == 1
        final_objective = final_objective + SINR_data(t, optimal_association(t));
    else
        handover_penalty = (optimal_association(t) ~= optimal_association(t-1)) * omega;
        final_objective = final_objective + SINR_data(t, optimal_association(t)) - handover_penalty;
    end
end

fprintf('\n=== 优化结果 ===\n');
fprintf('最终目标函数值: %.2f\n', final_objective);
fprintf('平均SINR: %.2f dB\n', average_SINR);
fprintf('最小SINR: %.2f dB\n', min_SINR);
fprintf('总切换次数: %d\n', total_handovers);
fprintf('SINR约束违反次数: %d\n', violation_count);
fprintf('切换频率: %.2f%%\n', (total_handovers/(T-1))*100);

%% 7. 增强的可视化（显示高度变化）
fprintf('\n正在生成可视化结果...\n');

figure('Position', [100, 100, 800, 600]);
hold on;
% 图1: 3D轨迹和场景布局
% 绘制GBS (红色圆柱体)
for m = 1:M
    [x_cyl, y_cyl, z_cyl] = cylinder(6, 20);
    surf(x_cyl + GBS_positions(m, 1), y_cyl + GBS_positions(m, 2), ...
         z_cyl * H_G, 'FaceColor', 'red', 'EdgeColor', 'none');
end

% 绘制障碍物 (灰色立方体)
for i = 1:length(obstacles)
    pos = obstacles(i).position;
    dim = obstacles(i).dimensions;
    
    % 立方体顶点
    vertices = [pos(1), pos(2), pos(3);
                pos(1)+dim(1), pos(2), pos(3);
                pos(1)+dim(1), pos(2)+dim(2), pos(3);
                pos(1), pos(2)+dim(2), pos(3);
                pos(1), pos(2), pos(3)+dim(3);
                pos(1)+dim(1), pos(2), pos(3)+dim(3);
                pos(1)+dim(1), pos(2)+dim(2), pos(3)+dim(3);
                pos(1), pos(2)+dim(2), pos(3)+dim(3)];
    
    % 立方体面
    faces = [1,2,3,4; 5,6,7,8; 1,2,6,5; 2,3,7,6; 3,4,8,7; 4,1,5,8];
    
    patch('Vertices', vertices, 'Faces', faces, ...
          'FaceColor', [0.7, 0.7, 0.7], 'FaceAlpha', 0.7, 'EdgeColor', 'k');
end

% 绘制轨迹和关联
colors = lines(M);
for t = 1:T-1
    current_bs = optimal_association(t);
    
    % 绘制轨迹线段
    plot3(trajectory(t:t+1,1), trajectory(t:t+1,2), trajectory(t:t+1,3), ...
          'Color', colors(current_bs,:), 'LineWidth', 2);
    
    % 标记切换点
    if t > 1 && optimal_association(t) ~= optimal_association(t-1)
        plot3(trajectory(t,1), trajectory(t,2), trajectory(t,3), 'ko', ...
              'MarkerSize', 5, 'MarkerFaceColor', 'k');
    end
end

% 标记起点和终点
plot3(U0(1), U0(2), U0(3), 'g^', 'MarkerSize', 12, 'MarkerFaceColor', 'g');
plot3(UF(1), UF(2), UF(3), 'bs', 'MarkerSize', 12, 'MarkerFaceColor', 'b');
text(U0(1), U0(2), U0(3), '起点', 'VerticalAlignment', 'bottom');
text(UF(1), UF(2), UF(3), '终点', 'VerticalAlignment', 'bottom');

xlabel('X (m)'); ylabel('Y (m)'); zlabel('高度 (m)');
title('无人机轨迹和场景布局');
daspect([1 1 0.25]);  % z轴放大，看着更高一点
% legend('GBS', '障碍物', '起点', '终点', '切换点', 'Location', 'best');
grid on; view(45, 30);


% 图2: SINR和高度随时间变化
figure('Position', [100, 100, 800, 500]);
yyaxis left;
plot(1:T, SINR_data(sub2ind(size(SINR_data), (1:T)', optimal_association)), 'b-', 'LineWidth', 1.5);
ylabel('SINR (dB)');
ylim([0, 20]);

yyaxis right;
plot(1:T, trajectory(:,3), 'r-', 'LineWidth', 1.5);
ylabel('UAV高度 (m)');
ylim([80, 130]);

xlabel('时隙');
xlim([0, T]);
pbaspect([2 1 1]); 
title('SINR和UAV高度随时间变化图');
grid on;

% 标记切换点
handover_slots = find(diff(optimal_association) ~= 0) + 1;
hold on;
yyaxis left;
plot(handover_slots, SINR_data(sub2ind(size(SINR_data), handover_slots, optimal_association(handover_slots))), ...
     'ro', 'MarkerSize', 5, 'MarkerFaceColor', 'r');

legend('SINR', '切换点', 'UAV高度', 'Location', 'best');

fprintf('优化完成！基于预计算SINR地图的切换策略已生成。\n');

%% 8. 对比分析：贪婪算法 vs 动态规划

fprintf('\n正在与贪婪算法进行对比...\n');

% 贪婪算法：每个时隙选择SINR最大的基站
greedy_association = zeros(T, 1);
greedy_handovers = 0;
greedy_total_SINR = 0;
time_slots = 1:T;

for t = 1:T
    [max_SINR, greedy_association(t)] = max(SINR_data(t, :));
    greedy_total_SINR = greedy_total_SINR + max_SINR;
    
    if t > 1 && greedy_association(t) ~= greedy_association(t-1)
        greedy_handovers = greedy_handovers + 1;
    end
end

greedy_avg_SINR = greedy_total_SINR / T;
greedy_objective = greedy_total_SINR - omega * greedy_handovers;

fprintf('=== 算法对比 ===\n');
fprintf('              动态规划       贪婪算法\n');
fprintf('目标函数值:   %.2f         %.2f\n', final_objective, greedy_objective);
fprintf('平均SINR:     %.2f dB      %.2f dB\n', average_SINR, greedy_avg_SINR);
fprintf('切换次数:     %d           %d\n', total_handovers, greedy_handovers);
fprintf('切换频率:     %.2f%%        %.2f%%\n', (total_handovers/(T-1))*100, (greedy_handovers/(T-1))*100);

% 可视化对比
figure('Position', [100, 100, 1000, 400]);

subplot(1,2,1);
hold on;
plot(time_slots, optimal_association, 'k', 'LineWidth', 2, 'MarkerSize', 4);
plot(time_slots, greedy_association, 'r--s', 'LineWidth', 1, 'MarkerSize', 4);
ylim([1, 6]);
xlim([0, T]);
xlabel('时隙'); ylabel('关联基站索引');
title('基站关联序列对比');
legend('动态规划', '贪婪算法', 'Location', 'best');
grid on;

subplot(1,2,2);
% 计算两种算法的累计目标函数值
dp_cumulative = zeros(T, 1);
greedy_cumulative = zeros(T, 1);

dp_cumulative(1) = SINR_data(1, optimal_association(1));
greedy_cumulative(1) = SINR_data(1, greedy_association(1));

for t = 2:T
    dp_handover_penalty = (optimal_association(t) ~= optimal_association(t-1)) * omega;
    greedy_handover_penalty = (greedy_association(t) ~= greedy_association(t-1)) * omega;
    
    dp_cumulative(t) = dp_cumulative(t-1) + SINR_data(t, optimal_association(t)) - dp_handover_penalty;
    greedy_cumulative(t) = greedy_cumulative(t-1) + SINR_data(t, greedy_association(t)) - greedy_handover_penalty;
end

plot(time_slots, dp_cumulative, 'k-', 'LineWidth', 2);
hold on;
plot(time_slots, greedy_cumulative, 'r--', 'LineWidth', 1.5);
xlabel('时隙'); ylabel('累计目标函数值');
xlim([0, T]);
title('累计奖励对比');
legend('动态规划', '贪婪算法', 'Location', 'best');
grid on;

fprintf('\n优化完成！动态规划算法成功找到了最优切换策略。\n');

%% 3D轨迹可视化函数
function plot_trajectory_3d(trajectory, U0, UF, dt)
    figure('Position', [200, 200, 1200, 500]);
    
    % 3D轨迹图
    subplot(1,2,1);
    plot3(trajectory(:,1), trajectory(:,2), trajectory(:,3), 'b-', 'LineWidth', 2);
    hold on;
    plot3(U0(1), U0(2), U0(3), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
    plot3(UF(1), UF(2), UF(3), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
    
    % 绘制直线轨迹作为对比
    plot3([U0(1), UF(1)], [U0(2), UF(2)], [U0(3), UF(3)], 'k--', 'LineWidth', 1);
    
    grid on;
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('高度 (m)');
    title('无人机3D飞行轨迹');
    legend('飞行轨迹', '起点', '终点', '直线参考', '位置点', 'Location', 'best');
    view(45, 30);
    
    % 2D平面投影
    subplot(1,2,2);
    plot(trajectory(:,1), trajectory(:,2), 'b-', 'LineWidth', 2);
    hold on;
    plot(U0(1), U0(2), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
    plot(UF(1), UF(2), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
    
    % 绘制直线轨迹作为对比
    plot([U0(1), UF(1)], [U0(2), UF(2)], 'k--', 'LineWidth', 1);
    
    grid on;
    xlim([0 1000]); ylim([0 1000]);
    xlabel('X (m)'); ylabel('Y (m)');
    title('水平面飞行轨迹');
    legend('实际轨迹', '起点', '终点', '直线参考', 'Location', 'best');
    axis equal;
    
    % 显示轨迹统计信息
    fprintf('\n=== 轨迹统计信息 ===\n');
    total_distance = sum(sqrt(sum(diff(trajectory).^2, 2)));
    straight_distance = norm(UF - U0);
    actual_time = (length(trajectory) - 1) * dt;
    fprintf('实际飞行距离: %.2f m\n', total_distance);
    fprintf('起止直线距离: %.2f m\n', straight_distance);
    fprintf('路径效率: %.2f%%\n', straight_distance/total_distance * 100);
    fprintf('实际飞行时间: %.2f s\n', actual_time);
    fprintf('实际使用步数: %d\n', length(trajectory));
    
    % 验证起点和终点
    fprintf('起点位置: [%.2f, %.2f, %.2f]\n', trajectory(1,1), trajectory(1,2), trajectory(1,3));
    fprintf('终点位置: [%.2f, %.2f, %.2f]\n', trajectory(end,1), trajectory(end,2), trajectory(end,3));
    
    % 计算速度变化
    if length(trajectory) > 1
        speeds = sqrt(sum(diff(trajectory).^2, 2)) / dt;
        fprintf('平均速度: %.2f m/s\n', mean(speeds));
        fprintf('速度标准差: %.2f m/s\n', std(speeds));
        
        % 计算转向角度变化
        directions = diff(trajectory);
        directions = directions ./ vecnorm(directions, 2, 2);
        if size(directions, 1) > 1
            turn_angles = acosd(dot(directions(1:end-1,:), directions(2:end,:), 2));
            fprintf('平均转向角度: %.2f 度\n', mean(turn_angles));
            fprintf('最大转向角度: %.2f 度\n', max(turn_angles));
        end
    end
end
