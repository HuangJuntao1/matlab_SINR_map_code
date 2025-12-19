function is_LoS = check_LoS(GBS_pos, UAV_pos, obstacles)

% check_LoS Los/NLoS判断函数
% 输入：
%     GBS_pos：基站3D位置
%     UAV_pos：无人机3D位置
%     obstacles：建筑物信息（位置、三维）
% 输出：
%     is_LoS：true为LoS，false为NLoS

    is_LoS = true;
    
    % 简化的LoS检查：如果GBS和UAV的连线与任何障碍物相交，则为NLoS
    for i = 1:length(obstacles)
        if line_obstacle_intersection_3D(GBS_pos, UAV_pos, obstacles(i))
            is_LoS = false;
            return;
        end
    end
end
