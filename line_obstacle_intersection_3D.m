function intersect = line_obstacle_intersection_3D(pt1, pt2, obstacle)

% line_obstacle_intersection_3D 3D线段与障碍物相交检测
% 输入：
%     pt1：线段端点1
%     pt2：线段端点2
%     obstacles：建筑物信息（位置、三维）
% 输出：
%     intersect：true为相交，false为不相交

    % 简化的3D相交检测
    obs_pos = obstacle.position;
    obs_dim = obstacle.dimensions;
    
    % 障碍物的边界
    x_min = obs_pos(1); x_max = obs_pos(1) + obs_dim(1);
    y_min = obs_pos(2); y_max = obs_pos(2) + obs_dim(2);
    z_min = obs_pos(3); z_max = obs_pos(3) + obs_dim(3);
    
    % 检查线段是否与障碍物的AABB(轴对齐边界框)相交
    intersect = false;
    
    % 简化的检查：如果线段两个端点都在障碍物的同一侧，则不相交
    if (pt1(1) < x_min && pt2(1) < x_min) || (pt1(1) > x_max && pt2(1) > x_max) || ...
       (pt1(2) < y_min && pt2(2) < y_min) || (pt1(2) > y_max && pt2(2) > y_max) || ...
       (pt1(3) < z_min && pt2(3) < z_min) || (pt1(3) > z_max && pt2(3) > z_max)
        return;
    end
    
    % 更精确的检查：使用参数化线段与平面的相交检测
    t_values = [];
    
    % 检查与x平面的相交
    if abs(pt2(1) - pt1(1)) > 1e-10
        t_xmin = (x_min - pt1(1)) / (pt2(1) - pt1(1));
        t_xmax = (x_max - pt1(1)) / (pt2(1) - pt1(1));
        if t_xmin >= 0 && t_xmin <= 1, t_values = [t_values, t_xmin]; end %将现有的 t_values 数组和新的 t_xmin 值拼接成一个新数组，然后赋值给 t_values
        if t_xmax >= 0 && t_xmax <= 1, t_values = [t_values, t_xmax]; end
    end
    
    % 检查与y平面的相交
    if abs(pt2(2) - pt1(2)) > 1e-10
        t_ymin = (y_min - pt1(2)) / (pt2(2) - pt1(2));
        t_ymax = (y_max - pt1(2)) / (pt2(2) - pt1(2));
        if t_ymin >= 0 && t_ymin <= 1, t_values = [t_values, t_ymin]; end
        if t_ymax >= 0 && t_ymax <= 1, t_values = [t_values, t_ymax]; end
    end
    
    % 检查与z平面的相交
    if abs(pt2(3) - pt1(3)) > 1e-10
        t_zmin = (z_min - pt1(3)) / (pt2(3) - pt1(3));
        t_zmax = (z_max - pt1(3)) / (pt2(3) - pt1(3));
        if t_zmin >= 0 && t_zmin <= 1, t_values = [t_values, t_zmin]; end
        if t_zmax >= 0 && t_zmax <= 1, t_values = [t_values, t_zmax]; end
    end
    
    % 如果有交点参数，检查交点是否在障碍物边界内
    for t = t_values
        intersection_pt = pt1 + t * (pt2 - pt1);
        if intersection_pt(1) >= x_min && intersection_pt(1) <= x_max && ...
           intersection_pt(2) >= y_min && intersection_pt(2) <= y_max && ...
           intersection_pt(3) >= z_min && intersection_pt(3) <= z_max
            intersect = true;
            return;
        end
    end
end
