%% 主函数：基于单个基站的SINR地图构建
% 修改内容：为每个基站构建单独的SINR地图，而不是一张综合地图
% 原方法：一张SINR地图，每个位置选择最佳基站
% 新方法：M张SINR地图，每个基站对应一张地图

clear; clc; close all;

%% 1. 参数设置
fprintf('正在初始化参数...\n');

% 系统参数
L = 1000;                    % 水平区域边长 (m)
H_min = 80; H_max = 130;    % UAV飞行高度范围 (m)
H_G = 15;                   % GBS高度 (m)
M = 6;                      % GBS数量
fc = 2e9;                   % 载波频率 2GHz

% 功率参数
P_total_dBm = 46;           % GBS总发射功率 (dBm)
P_total = 10^((P_total_dBm-30)/10); % 转换为W
num_RBs = 50;               % RB数量
P_per_RB = P_total / num_RBs; % 每RB发射功率 (W)

% 噪声参数
noise_spectral_density_dBm = -169; % 噪声功率谱密度 (dBm/Hz)
noise_figure_dB = 9;               % 噪声系数 (dB)
RB_bandwidth = 180e3;              % RB带宽 (Hz)
noise_power_dBm = noise_spectral_density_dBm + 10*log10(RB_bandwidth) + noise_figure_dB;
sigma2 = 10^((noise_power_dBm-30)/10); % 噪声功率 (W)

% 网格参数
delta_D = 5;               % 网格粒度 (m)
D = L / delta_D;            % 水平网格点数

% 下倾天线参数
N_ant = 8;                  % 天线数量
theta_tilt = -10;           % 下倾角度 (度)

% 加载因子 (论文中给出的值)
% loading_factors = [0.0318, 0.6561, 0.3223, 0.9679, 0.2598, 0.7672];
rng(88);
loading_factors = round(rand(1, 9), 4) / 10;
% disp(loading_factors);

% 多高度配置
delta_H = 1;                         % SINR地图高度间隔
height_range = H_min:delta_H:H_max;  % 90m到130m，间隔 ΔH m
num_heights = length(height_range);

fprintf('参数初始化完成\n');

%% 2. 场景生成
fprintf('正在生成场景...\n');

% 2.1 GBS位置生成
GBS_positions = [213, 850, 15;
                 300, 350, 15;
                 490, 580, 15;
                 520, 190, 15;
                 800, 800, 15;
                 920, 190, 15];

% % 固定随机种子保证可重复性
% rng(6516)
% 
% % 网格划分
% grid_size = ceil(sqrt(M)); % 网格大小
% cell_size = L / grid_size;
% 
% % 在每个网格单元内随机生成位置
% GBS_positions = zeros(M, 3);
% used_cells = false(grid_size, grid_size);
% count = 0;
% 
% for i = 1:grid_size
%     for j = 1:grid_size
%         if count >= M
%             break;
%         end
%         
%         % 在网格单元内随机位置
%         x_min = (i-1) * cell_size;
%         y_min = (j-1) * cell_size;
%         
%         GBS_positions(count+1, 1) = x_min + rand() * cell_size;
%         GBS_positions(count+1, 2) = y_min + rand() * cell_size;
%         GBS_positions(count+1, 3) = H_G;
%         
%         count = count + 1;
%         used_cells(i, j) = true;
%     end
%     if count >= M
%         break;
%     end
% end
% 
% % 如果网格数量多于基站数量，随机选择网格
% if count < M
%     available_cells = find(~used_cells);
%     selected_cells = available_cells(randperm(length(available_cells), M-count));
%     
%     for k = 1:length(selected_cells)
%         [i, j] = ind2sub([grid_size, grid_size], selected_cells(k));
%         x_min = (i-1) * cell_size;
%         y_min = (j-1) * cell_size;
%         
%         GBS_positions(count+k, 1) = x_min + rand() * cell_size;
%         GBS_positions(count+k, 2) = y_min + rand() * cell_size;
%         GBS_positions(count+k, 3) = H_G;
%     end
% end

%固定随机种子
rng(42980);

% 2.2 障碍物生成 (80个立方体障碍物)
num_obstacles = 80;
obstacles = struct('position', {}, 'dimensions', {});

for i = 1:num_obstacles
    % 长宽在[20,60]m均匀分布
    length_width = 20 + 40 * rand(1, 2);
    
    % 位置随机，确保在区域内
    pos_xy = rand(1, 2) .* (L - length_width - 20) + 10;
    
    % 高度Rayleigh分布，截断到80m
    desired_mean = 25;   % 高度均值为25m
    rayleigh_param = desired_mean / sqrt(pi/2); % Rayleigh分布参数
    height = min(raylrnd(rayleigh_param), 80);
    
    obstacles(i).position = [pos_xy, 0];
    obstacles(i).dimensions = [length_width, height];
end

fprintf('场景生成完成: %d个GBS, %d个障碍物\n', M, num_obstacles);

%% 3. 可视化场景布局
fprintf('正在可视化场景布局...\n');

figure('Position', [100, 100, 1200, 500]);

% 子图1: 水平布局
subplot(1, 2, 1);
hold on;

% 绘制GBS位置
scatter(GBS_positions(:, 1), GBS_positions(:, 2), 150, 'ro', 'filled');
text(GBS_positions(:, 1), GBS_positions(:, 2), cellstr(num2str((1:M)')), ...
    'Color', 'white', 'FontSize', 12, 'HorizontalAlignment', 'center');

% 绘制障碍物
for i = 1:num_obstacles
    pos = obstacles(i).position;
    dim = obstacles(i).dimensions;
    rectangle('Position', [pos(1), pos(2), dim(1), dim(2)], ...
              'FaceColor', [0.7, 0.7, 0.7], 'EdgeColor', 'k');
end
     
xlabel('X (m)'); ylabel('Y (m)');
title('场景布局 - 俯视图');
axis equal; grid on;
xlim([0, L]); ylim([0, L]);
legend('GBS', '障碍物', 'Location', 'best'); %创建图例，自动选择最佳位置

% 子图2: 3D布局
subplot(1, 2, 2);
hold on;

% 绘制GBS (红色圆柱体)
for m = 1:M
    [x_cyl, y_cyl, z_cyl] = cylinder(6, 20);
    surf(x_cyl + GBS_positions(m, 1), y_cyl + GBS_positions(m, 2), ...
         z_cyl * H_G, 'FaceColor', 'red', 'EdgeColor', 'none');
end

% 绘制障碍物 (灰色立方体)
for i = 1:num_obstacles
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

xlabel('X (m)'); ylabel('Y (m)'); zlabel('高度 (m)');
title('场景布局 - 3D视图');
% axis equal;
daspect([1 1 0.25]);  % z轴放大为原来的两倍，看着更高一点
grid on;
view(45, 30);

fprintf('场景可视化完成\n');

%% 4. 构建各基站的全高度SINR地图
fprintf('\n正在构建各基站的SINR地图（全高度）...\n');
% H_fixed = 110;
% [SINR_maps, channel_gain_maps] = build_individual_SINR_maps(...
%     GBS_positions, loading_factors, H_fixed, delta_D, D, P_per_RB, sigma2, fc, theta_tilt, N_ant, obstacles);
[SINR_maps_all, channel_gain_maps_all] = build_individual_SINR_maps(...
    GBS_positions, loading_factors, height_range, delta_D, D, P_per_RB, sigma2, fc, theta_tilt, N_ant, obstacles);
fprintf('全高度SINR地图构建完成！\n');

%% 5.交互式高度选择系统
fprintf('\n=== 交互式高度选择系统 ===\n');
fprintf('支持的高度范围: %d-%d米\n', H_min, H_max);

while true
    fprintf('\n请输入要显示的高度（输入0退出）: ');
    user_input = input('');
    
    if user_input == 0
        fprintf('退出系统。\n');
        break;
    end
    
    if user_input < H_min || user_input > H_max
        fprintf('错误：高度必须在 %d-%d 米范围内！\n', H_min, H_max);
        continue;
    end
    
    % 找到最接近的高度索引
    [~, h_idx] = min(abs(height_range - user_input));
    selected_height = height_range(h_idx);
    
    fprintf('显示高度 %dm 的SINR地图...\n', selected_height);
    
    % 提取当前高度的SINR地图
    current_SINR_maps = SINR_maps_all(:, :, :, h_idx);
    current_channel_gain_maps = channel_gain_maps_all(:, :, :, h_idx);
    
    % 可视化当前高度的SINR地图
    visualize_height_maps(current_SINR_maps, current_channel_gain_maps, ...
        GBS_positions, obstacles, selected_height, delta_D, D);
end

%% 6.高度对比分析
fprintf('\n正在生成高度对比分析...\n');

% 选择几个关键高度进行对比分析
key_heights = [80, 90, 100, 110, 120, 130];
key_indices = arrayfun(@(h) find(height_range == h), key_heights);
[X, Y] = meshgrid((1:D)*delta_D, (1:D)*delta_D);

figure('Position', [100, 100, 1400, 800]);
for i = 1:length(key_heights)
    subplot(2, 3, i);
    h_idx = key_indices(i);

    % 计算该高度的最大SINR地图
    max_SINR_map = max(SINR_maps_all(:, :, :, h_idx), [], 3);

    h = pcolor(X, Y, max_SINR_map');
    set(h, 'EdgeColor', 'none');
    shading interp;
    colormap(jet);
    caxis([5, 20]);
    colorbar;
    hold on;

    scatter(GBS_positions(:, 1), GBS_positions(:, 2), 80, 'wo', 'filled', ...
        'MarkerEdgeColor', 'k', 'LineWidth', 1);

    xlabel('X (m)'); ylabel('Y (m)');
    title(sprintf('高度 %dm - 最大SINR地图', key_heights(i)));
    axis equal tight;
    grid on;
end

sgtitle('不同高度层的最大SINR对比', 'FontSize', 16, 'FontWeight', 'bold');

fprintf('多高度SINR地图系统准备就绪！\n');

%% SINR地图数据保存
fprintf('正在保存SINR地图数据...\n');
    
    % 创建数据结构
    SINR_data_struct = struct();
    SINR_data_struct.SINR_maps_all = SINR_maps_all;
    SINR_data_struct.channel_gain_maps_all = channel_gain_maps_all;
    SINR_data_struct.GBS_positions = GBS_positions;
    SINR_data_struct.loading_factors = loading_factors;
    SINR_data_struct.height_range = height_range;
    SINR_data_struct.delta_D = delta_D;
    SINR_data_struct.D = D;
    SINR_data_struct.L = L;
    SINR_data_struct.M = M;
    SINR_data_struct.obstacles = obstacles;
    SINR_data_struct.system_params = struct(...
        'P_per_RB', P_per_RB, ...
        'sigma2', sigma2, ...
        'fc', fc, ...
        'N_ant', N_ant, ...
        'theta_tilt', theta_tilt);
    
    % 保存到mat文件
    filename = sprintf('SINR_maps_data_%s.mat', datestr(now, 'yyyymmdd_HHMMSS'));
    save(filename, 'SINR_data_struct', '-v7.3');
    
    fprintf('SINR地图数据已保存到: %s\n', filename);
    fprintf('数据大小: %.2f MB\n', get_file_size(filename));
    
    % 显示数据统计信息
    display_data_stats(SINR_data_struct);
