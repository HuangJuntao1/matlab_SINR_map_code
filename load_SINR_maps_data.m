function SINR_data_struct = load_SINR_maps_data(filename)

% 数据加载函数
% 使用方法：
%   方式1：自动加载最新文件
%   data = load_SINR_maps_data();
% 
%   方式2：加载指定文件
%   data = load_SINR_maps_data('SINR_maps_data_20231025_143022.mat');

    if nargin < 1
        % 如果没有指定文件，查找最新的数据文件
        file_list = dir('SINR_maps_data_*.mat');
        if isempty(file_list)
            error('未找到SINR地图数据文件！');
        end
        [~, idx] = max([file_list.datenum]);
        filename = file_list(idx).name;
    end
    
    fprintf('正在加载SINR地图数据: %s\n', filename);
    loaded_data = load(filename);
    SINR_data_struct = loaded_data.SINR_data_struct;
    
    fprintf('数据加载完成！\n');
    display_data_stats(SINR_data_struct);
end