function h = calculate_channel_gain(GBS_pos, UAV_pos, obstacles, antenna_gain_dB, fc)

% calculate_channel_gain 信道增益计算（3GPP UMi模型）
% 输入：
%     GBS_pos：基站3D位置
%     UAV_pos：无人机3D位置
%     obstacles：建筑物信息（位置、三维）
%     antenna_gain_dB：天线增益（dB）
%     fc：载波频率
% 输出：
%     h：信道增益（线性值）

    % 判断LoS/NLoS
    is_LoS = check_LoS(GBS_pos, UAV_pos, obstacles);
    
    % 3D距离 (km)
    d_3D = norm(GBS_pos - UAV_pos);
    H_uav = UAV_pos(3);
    
    % 根据3GPP UMi模型计算路径损耗
    if is_LoS
        % LoS路径损耗
        PL_LoS_dB = 30.9 + (22.25 - 0.5 * log10(H_uav)) * log10(d_3D) + 20 * log10(fc/1e9);
%         PL_LoS_dB = 28 + 22 * log10(d_3D) + 20 * log10(fc/1e9);
        PL_FS_dB = 20 * log10(d_3D) + 20 * log10(fc/1e9) + 20 * log10(4 * pi / 3e8);
        PL_dB = max(PL_LoS_dB, PL_FS_dB);
    else
        % NLoS路径损耗
        PL_NLoS_dB = 32.4 + (43.2 - 7.6 * log10(H_uav)) * log10(d_3D) + 20 * log10(fc/1e9);
%         PL_NLoS_dB = -17.5 + 20 * log10(40 * pi * fc / 3e9) + (46 - 7 * log10(H_uav)) * log10(d_3D);
        PL_LoS_temp_dB = 30.9 + (22.25 - 0.5 * log10(H_uav)) * log10(d_3D) + 20 * log10(fc/1e9);
%         PL_LoS_temp_dB = 28 + 22.25 * log10(d_3D) + 20 * log10(fc/1e9);
        PL_dB = max(PL_NLoS_dB, PL_LoS_temp_dB);
    end
    
    % 总信道增益 (dB)
    h_dB = antenna_gain_dB - PL_dB;
    
    % 转换为线性值
    h = 10^(h_dB / 10);
end