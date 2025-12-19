function gain_dB = downtilt_antenna_gain(GBS_pos, UAV_pos, theta_tilt, N_ant, fc)

% downtilt_antenna_gain 下倾天线增益计算
% 输入：
%     GBS_pos：基站3D位置
%     UAV_pos：无人机3D位置
%     theta_tilt：天线下倾角度（向下倾斜为负值）
%     N_ant：ULA阵列天线元件个数
%     fc：载波频率（没用上）
% 输出：
%     gain_dB：天线总增益（单位dB）

    % 计算3D、2D距离
    d_3D = norm(GBS_pos - UAV_pos);
    d_2D = norm(GBS_pos(1:2) - UAV_pos(1:2));
    
    % 计算仰角
    elevation_angle = atan2d(UAV_pos(3) - GBS_pos(3), d_2D); %仰角（度）
    theta_elevation_rad = deg2rad(elevation_angle); % 转换为弧度
    
    %下倾角转化为弧度
    theta_D_rad = deg2rad(theta_tilt);
    
%     % 计算相对于天线主瓣的角度差
%     theta_diff = elevation_angle - theta_tilt;
    
    % 3GPP天线元件参数
    theta_3dB = 65;     % 3dB半功率波束宽度（度）
    G_max = 30;         % 天线零点阈值/等效最大增益 (dB)
    
    % 天线元件增益计算
    theta_3dB_rad = deg2rad(theta_3dB); %半功率波束宽度转化为弧度
    G_e = -min(12 * (theta_elevation_rad / theta_3dB_rad)^2, G_max);
    
    %阵列因子计算
    numerator = sin((N_ant * pi / 2) * (sin(theta_elevation_rad) - sin(theta_D_rad)));
    denominator = sin((pi / 2) * (sin(theta_elevation_rad) - sin(theta_D_rad)));
    if abs(denominator) < 1e-10     %避免除零错误
        A_f = N_ant / sqrt(N_ant);
    else
        A_f = 1 / sqrt(N_ant) * (numerator / denominator);
    end
    
    %阵列功率增益计算
    G_f = 10 * log10(A_f^2);
    
    %总的天线增益计算
    gain_dB = G_e + G_f;
end

% 修改天线增益计算
% function gain_dB = downtilt_antenna_gain(GBS_pos, UAV_pos, theta_tilt, N_ant, fc)
%     % 计算3D、2D距离
%     d_3D = norm(GBS_pos - UAV_pos);
%     d_2D = norm(GBS_pos(1:2) - UAV_pos(1:2));
%     
%     % 计算仰角
%     elevation_angle = atan2d(UAV_pos(3) - GBS_pos(3), d_2D);
%     
%     % 3GPP天线参数 - 调整参数
%     theta_3dB = 65;     % 3dB半功率波束宽度（度）
%     G_max = 30;          % 调整最大增益为更合理的值
%     
%     % 简化但更合理的天线增益模型
%     theta_diff = abs(elevation_angle - theta_tilt);
%     
%     if theta_diff <= theta_3dB/2
%         % 在主瓣范围内
%         gain_dB = G_max - 12 * (theta_diff / (theta_3dB/2))^2;
%     else
%         % 在主瓣范围外
%         gain_dB = G_max - 12 - 15 * log10(theta_diff / (theta_3dB/2));
%     end
%     
%     % 确保增益不会太低
%     gain_dB = max(gain_dB, -10);
% end