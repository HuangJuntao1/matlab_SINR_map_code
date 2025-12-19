%% 提取保存的SINR地图数据，绘制全高度SINR地图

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

%% 4. 提取各基站的全高度SINR地图
SINR_data_struct = load_SINR_maps_data();
SINR_maps_all = SINR_data_struct.SINR_maps_all;
channel_gain_maps_all = SINR_data_struct.channel_gain_maps_all;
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
