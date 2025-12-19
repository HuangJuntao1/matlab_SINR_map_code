function [SINR_maps, channel_gain_maps] = build_individual_SINR_maps(...
    GBS_positions, loading_factors, height_range, delta_D, D, P_per_RB, sigma2, fc, theta_tilt, N_ant, obstacles)

% build_individual_SINR_maps 为每个基站单独构建一张SINR地图（同时也构建了信道增益地图CGM）
% 输入：
%     GBS_positions：基站3D位置
%     loading_factors：基站负载因子
%     height_range：无人机飞行高度范围
%     delta_D：地图网格粒度
%     D：地图单边网格数量 = L/ΔD
%     P_per_RB：分配给每个RB的发射功率
%     sigma2：噪声功率
%     fc：载波频率
%     theta_tilt：天线下倾角度（下倾为负值）
%     N_ant：ULA阵列天线元件个数
%     obstacles：建筑物信息（位置、三维）
% 输出：
%     SINR_maps：SINR地图
%     channel_gain_maps：信道增益地图
    
    num_heights = length(height_range);
    SINR_maps = zeros(D, D, size(GBS_positions, 1), num_heights);
    channel_gain_maps = zeros(D, D, size(GBS_positions, 1), num_heights);
    
    for h_idx = 1:num_heights
        H_current = height_range(h_idx);
        fprintf('正在构建高度 %dm 的SINR地图 (%d/%d)...\n', H_current, h_idx, num_heights);
        
        fprintf('正在构建高度 %dm 的信道增益地图(%d/%d)...\n', H_current, h_idx, num_heights);
        
        % 构建当前高度的信道增益地图
        for m = 1:size(GBS_positions, 1)
            fprintf('  处理GBS %d的信道增益...\n', m);
            for i = 1:D
                for j = 1:D
                    % UAV位置
                    UAV_pos = [(i-0.5)*delta_D, (j-0.5)*delta_D, H_current];
                    
                    % 计算天线增益
                    antenna_gain_dB = downtilt_antenna_gain(...
                        GBS_positions(m, :), UAV_pos, theta_tilt, N_ant, fc);
                    
                    % 计算信道增益
                    channel_gain_maps(i, j, m, h_idx) = calculate_channel_gain(...
                        GBS_positions(m, :), UAV_pos, obstacles, antenna_gain_dB, fc);
                end
            end
        end
        
        fprintf('\n正在构建各基站的SINR地图...\n');
        
        % 构建当前高度的SINR地图
        for i = 1:D
            for j = 1:D
                for m = 1:size(GBS_positions, 1)
                    signal_power = P_per_RB * channel_gain_maps(i, j, m, h_idx);
                    
                    interference_power = 0;
                    for m_prime = 1:size(GBS_positions, 1)
                        if m_prime ~= m
                            interference_power = interference_power + ...
                                loading_factors(m_prime) * P_per_RB * channel_gain_maps(i, j, m_prime, h_idx);
                        end
                    end
                    
                    SINR_linear = signal_power / (interference_power + sigma2);
                    SINR_maps(i, j, m, h_idx) = 10 * log10(SINR_linear);
                end
            end
        end
    end
    
    fprintf('所有高度层的SINR地图构建完成\n');
end

% %单一高度
% function [SINR_maps, channel_gain_maps] = build_individual_SINR_maps(...
%     GBS_positions, loading_factors, H_fixed, delta_D, D, P_per_RB, sigma2, fc, theta_tilt, N_ant, obstacles)
%     
%     fprintf('正在构建信道增益地图...\n');
%     
%     % 初始化地图
%     SINR_maps = zeros(D, D, size(GBS_positions, 1));  % M张SINR地图
%     channel_gain_maps = zeros(D, D, size(GBS_positions, 1));
%     
%     % 构建所有GBS的信道增益地图
%     for m = 1:size(GBS_positions, 1)
%         fprintf('  处理GBS %d的信道增益...\n', m);
%         
%         for i = 1:D
%             for j = 1:D
%                 % UAV位置
%                 UAV_pos = [(i-0.5)*delta_D, (j-0.5)*delta_D, H_fixed];
%                 
%                 % 计算天线增益
%                 antenna_gain_dB = downtilt_antenna_gain(GBS_positions(m, :), UAV_pos, theta_tilt, N_ant, fc);
%                 
%                 % 计算信道增益
%                 channel_gain_maps(i, j, m) = calculate_channel_gain(...
%                     GBS_positions(m, :), UAV_pos, obstacles, antenna_gain_dB, fc);
%             end
%         end
%     end
%     
%     fprintf('\n正在构建各基站的SINR地图...\n');
%     
%     % 为每个基站构建SINR地图
%     for m = 1:size(GBS_positions, 1)
%         fprintf('  构建GBS %d的SINR地图...\n', m);
%         
%         for i = 1:D
%             for j = 1:D
%                 % 当前基站m的信号功率
%                 signal_power = P_per_RB * channel_gain_maps(i, j, m);
%                 
%                 % 干扰功率 (来自其他所有GBS)
%                 interference_power = 0;
%                 for m_prime = 1:size(GBS_positions, 1)
%                     if m_prime ~= m
%                         interference_power = interference_power + ...
%                             loading_factors(m_prime) * P_per_RB * channel_gain_maps(i, j, m_prime);
%                     end
%                 end
%                 
%                 % SINR计算 (假设连接到基站m)
%                 SINR_m = signal_power / (interference_power + sigma2);
%                 
%                 % 存储到对应的SINR地图
%                 SINR_maps(i, j, m) = 10 * log10(SINR_m); % 转换为dB
%             end
%         end
%     end
%     
%     fprintf('各基站SINR地图构建完成\n');
% end
