function display_data_stats(data_struct)

%     数据统计显示
%     输出示例：
%     === SINR地图数据统计 ===
%     高度层数量: 41 (90-130m)
%     网格分辨率: 10.0 m
%     网格点数: 100 x 100
%     基站数量: 6
%     SINR地图数据维度: [100 100 6 41]
%     信道增益数据维度: [100 100 6 41]
%     总位置点数: 2460000

    fprintf('\n=== SINR地图数据统计 ===\n');
    fprintf('高度层数量: %d (%d-%dm)\n', length(data_struct.height_range), ...
        min(data_struct.height_range), max(data_struct.height_range));
    fprintf('网格分辨率: %.1f m\n', data_struct.delta_D);
    fprintf('网格点数: %d x %d\n', data_struct.D, data_struct.D);
    fprintf('基站数量: %d\n', data_struct.M);
    fprintf('SINR地图数据维度: %s\n', mat2str(size(data_struct.SINR_maps_all)));
    fprintf('信道增益数据维度: %s\n', mat2str(size(data_struct.channel_gain_maps_all)));
    
    % 计算数据覆盖范围
    total_locations = data_struct.D * data_struct.D * data_struct.M * length(data_struct.height_range);
    fprintf('总位置点数: %d\n', total_locations);
end