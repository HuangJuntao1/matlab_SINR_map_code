% 3. SINR数据提取函数
function SINR_values = extract_SINR_from_maps(trajectory, SINR_maps_all, height_range, delta_D, D)
    % 从预计算的SINR地图中提取轨迹上各点的SINR值
    
    T = size(trajectory, 1);
    M = size(SINR_maps_all, 3);
    SINR_values = zeros(T, M);
    
    fprintf('正在从SINR地图提取轨迹数据...\n');
    
    for t = 1:T
        UAV_pos = trajectory(t, :);
        
        % 找到最接近的高度索引
        [~, h_idx] = min(abs(height_range - UAV_pos(3)));
        actual_height = height_range(h_idx);
        
        % 计算网格索引
        i = round(UAV_pos(1) / delta_D);
        j = round(UAV_pos(2) / delta_D);
        
        % 确保索引在有效范围内
        i = max(1, min(i, D));
        j = max(1, min(j, D));
        
        % 提取所有基站的SINR值
        for m = 1:M
            SINR_values(t, m) = SINR_maps_all(i, j, m, h_idx);
        end
        
%         % 显示进度
%         if mod(t, 10) == 0
%             fprintf('  进度: %d/%d (高度: %.1fm)\n', t, T, actual_height);
%         end
    end
    
    fprintf('SINR数据提取完成\n');
end
