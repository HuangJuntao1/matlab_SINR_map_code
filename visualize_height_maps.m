function visualize_height_maps(SINR_maps, channel_gain_maps, GBS_positions, obstacles, height, delta_D, D)

% build_individual_SINR_maps 为每个基站单独构建一张SINR地图（同时也构建了信道增益地图CGM）
% 输入：
%     SINR_maps：SINR地图
%     channel_gain_maps：信道增益地图
%     GBS_positions：基站3D位置
%     obstacles：建筑物信息（位置、三维）
%     height：地图高度
%     delta_D：地图网格粒度
%     D：地图单边网格数量 = L/ΔD
% 输出：
%     画出每个基站的SINR地图、SINR_map的3D曲面图、信道增益地图
%     SINR等高线图、基于SINR的关联概率图、性能统计
%     各个基站SINR地图的综合视图
%     全基站性能统计分析

    M = size(GBS_positions, 1);
    [X, Y] = meshgrid((1:D)*delta_D, (1:D)*delta_D);
    
    %% 为每个基站创建单独的SINR地图可视化
    for m = 1:M
        figure('Position', [100, 100, 1600, 800], ...
            'Name', sprintf('高度 %dm - GBS %d 的SINR地图', height, m));
        
        % 子图1: SINR地图
        subplot(2, 3, 1);
        h1 = pcolor(X, Y, SINR_maps(:, :, m)');
        set(h1, 'EdgeColor', 'none');
        shading interp;
        colormap(jet);
        caxis([-15, 20]);
        colorbar;
        hold on;
        
        % 标记所有GBS位置
        scatter(GBS_positions(:, 1), GBS_positions(:, 2), 100, 'wo', 'filled', ...
            'MarkerEdgeColor', 'k', 'LineWidth', 1);
        
        % 突出显示当前基站
        scatter(GBS_positions(m, 1), GBS_positions(m, 2), 200, 'ro', 'filled', ...
            'MarkerEdgeColor', 'k', 'LineWidth', 0.5);
        
        text(GBS_positions(:, 1), GBS_positions(:, 2), cellstr(num2str((1:M)')), ...
            'Color', 'black', 'FontSize', 10, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
        
        % 标记障碍物
        for i = 1:length(obstacles)
            pos = obstacles(i).position;
            dim = obstacles(i).dimensions;
            rectangle('Position', [pos(1), pos(2), dim(1), dim(2)], ...
                      'FaceColor', [0.3, 0.3, 0.3, 0.5], 'EdgeColor', 'k', 'LineWidth', 1);
        end
        
        xlabel('X (m)'); ylabel('Y (m)');
        title(sprintf('GBS %d SINR地图 [dB] ', m));
        axis equal tight;
        grid on;
        
        % 子图2: 3D曲面图
        subplot(2, 3, 2);
        surf(X, Y, SINR_maps(:, :, m)', 'EdgeColor', 'none', 'FaceAlpha', 0.9);
        colormap(jet);
        caxis([-15, 20]);
        colorbar;
        hold on;
        
        scatter3(GBS_positions(m, 1), GBS_positions(m, 2), ...
            max(SINR_maps(:, :, m), [], 'all') + 2, ...
            150, 'ro', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 1);
        
        xlabel('X (m)'); ylabel('Y (m)'); zlabel('SINR (dB)');
        title(sprintf('GBS %d SINR 3D曲面', m));
        grid on;
        view(45, 30);
        
        % 子图3: 信道增益地图
        subplot(2, 3, 3);
        channel_gain_dB = 10 * log10(channel_gain_maps(:, :, m));
        h3 = pcolor(X, Y, channel_gain_dB');
        set(h3, 'EdgeColor', 'none');
        shading interp;
        colormap(jet);
        caxis([-120, -90]);
        colorbar;
        hold on;
        
        scatter(GBS_positions(m, 1), GBS_positions(m, 2), 150, 'ro', 'filled', ...
            'MarkerEdgeColor', 'k', 'LineWidth', 1);
        
        xlabel('X (m)'); ylabel('Y (m)');
        title(sprintf('GBS %d 信道增益 [dB]', m));
        axis equal tight;
        grid on;
        
        % 子图4: 等高线图
        subplot(2, 3, 4);
        contourf(X, Y, SINR_maps(:, :, m)', 20, 'LineColor', 'none');
        colormap(jet);
        caxis([-15, 20]);
        colorbar;
        hold on;
        
        scatter(GBS_positions(m, 1), GBS_positions(m, 2), 150, 'ro', 'filled', ...
            'MarkerEdgeColor', 'k', 'LineWidth', 1);
        
        xlabel('X (m)'); ylabel('Y (m)');
        title(sprintf('GBS %d SINR等高线', m));
        axis equal tight;
        grid on;
        
        % 子图5: 关联概率图（基于SINR）
        subplot(2, 3, 5);
        % 计算每个位置最佳基站的概率分布
        association_prob = zeros(D, D);
        for i = 1:D
            for j = 1:D
                [~, best_bs] = max(SINR_maps(i, j, :));
                if best_bs == m
                    association_prob(i, j) = 1;
                else
                    % 基于SINR差异计算关联概率
                    sinr_diff = SINR_maps(i, j, m) - max(SINR_maps(i, j, :));
                    association_prob(i, j) = 1 ./ (1 + exp(-0.5 * sinr_diff));
                end
            end
        end
        
        h5 = pcolor(X, Y, association_prob');
        set(h5, 'EdgeColor', 'none');
        shading interp;
        colormap(jet);
        colorbar;
        caxis([0, 1]);
        hold on;
        
        scatter(GBS_positions(m, 1), GBS_positions(m, 2), 200, 'ro', 'filled', ...
            'MarkerEdgeColor', 'k', 'LineWidth', 3);
        
        xlabel('X (m)'); ylabel('Y (m)');
        title(sprintf('GBS %d 关联概率', m));
        axis equal tight;
        grid on;
        
        % 子图6: 性能统计
        subplot(2, 3, 6);
        current_SINR = SINR_maps(:, :, m);
        valid_SINR = current_SINR(isfinite(current_SINR));
        
        stats_text = sprintf(['GBS %d 在 %dm 高度性能统计:\n\n' ...
                            '平均 SINR: %.2f dB\n' ...
                            '最大 SINR: %.2f dB\n' ...
                            '最小 SINR: %.2f dB\n' ...
                            '标准差: %.2f dB\n' ...
                            '覆盖率 (>0dB): %.1f%%\n' ...
                            '覆盖率 (>5dB): %.1f%%'], ...
                            m, height, ...
                            mean(valid_SINR), max(valid_SINR), min(valid_SINR), std(valid_SINR), ...
                            sum(valid_SINR >= 0)/numel(valid_SINR)*100, ...
                            sum(valid_SINR >= 5)/numel(valid_SINR)*100);
        
        text(0.1, 0.5, stats_text, 'FontSize', 13, 'VerticalAlignment', 'middle');
        axis off;
        
        % 添加总标题
        sgtitle(sprintf('GBS %d 通信性能分析（高度 %dm ）', m, height), ...
            'FontSize', 14, 'FontWeight', 'bold');
    end
 
    %% 生成各个基站SINR地图的综合视图
    fprintf('正在生成所有基站SINR地图的综合可视化...\n');

    figure('Position', [100, 100, 1200, 700], 'Name', '所有基站SINR地图综合视图');

    % 根据基站数量确定子图布局
    if M <= 4
        rows = 2; cols = 2;
    elseif M <= 6
        rows = 2; cols = 3;
    elseif M <= 9
        rows = 3; cols = 3;
    else
        rows = 4; cols = ceil(M/4);
    end

    for m = 1:M
        subplot(rows, cols, m);

        % 显示当前基站的SINR地图
        h = pcolor(X, Y, SINR_maps(:, :, m)');
        set(h, 'EdgeColor', 'none');
        shading interp;
        colormap(jet);
        caxis([-15, 20]);
        colorbar;
        hold on;

        % 标记所有GBS位置
        scatter(GBS_positions(:, 1), GBS_positions(:, 2), 80, 'wo', 'filled', ...
            'MarkerEdgeColor', 'k', 'LineWidth', 1);

        % 突出显示当前基站
        scatter(GBS_positions(m, 1), GBS_positions(m, 2), 120, 'ro', 'filled', ...
            'MarkerEdgeColor', 'k', 'LineWidth', 1);

        text(GBS_positions(:, 1), GBS_positions(:, 2), cellstr(num2str((1:M)')), ...
            'Color', 'black', 'FontSize', 8, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');

        xlabel('X (m)'); ylabel('Y (m)');
        title(sprintf('GBS %d SINR地图', m));
        axis equal tight;
        grid on;
    end

    % 添加总标题
    sgtitle(sprintf('各基站SINR地图综合视图（高度 %dm ）', height), ...
            'FontSize', 14, 'FontWeight', 'bold');
        
    %% 性能统计分析
    fprintf('正在生成性能统计分析...\n');

    % 统计每个基站SINR地图的性能
    stats = struct();
    for m = 1:M
        current_SINR = SINR_maps(:, :, m);
        valid_SINR = current_SINR(isfinite(current_SINR));

        stats(m).mean_SINR = mean(valid_SINR);
        stats(m).std_SINR = std(valid_SINR);
        stats(m).max_SINR = max(valid_SINR);
        stats(m).min_SINR = min(valid_SINR);
        stats(m).coverage_ratio_0dB = sum(valid_SINR >= 0) / numel(valid_SINR);
        stats(m).coverage_ratio_5dB = sum(valid_SINR >= 5) / numel(valid_SINR);
    end

    % 显示统计结果
    fprintf('\n=== 各基站SINR性能统计 ===\n');
    fprintf('基站\t平均SINR(dB)\t标准差(dB)\t最大SINR(dB)\t最小SINR(dB)\t覆盖率(>0dB)\t覆盖率(>5dB)\n');
    for m = 1:M
        fprintf('GBS%d\t%.2f\t\t%.2f\t\t%.2f\t\t%.2f\t\t%.1f%%\t\t%.1f%%\n', ...
            m, stats(m).mean_SINR, stats(m).std_SINR, stats(m).max_SINR, ...
            stats(m).min_SINR, stats(m).coverage_ratio_0dB*100, stats(m).coverage_ratio_5dB*100);
    end

    % 可视化统计结果
    figure('Position', [100, 100, 1000, 400]);

    subplot(1, 2, 1);
    mean_SINRs = [stats.mean_SINR];
    bar(1:M, mean_SINRs);
    hold on;
    errorbar(1:M, mean_SINRs, [stats.std_SINR], 'k.', 'LineWidth', 2);
    xlabel('基站索引');
    ylabel('平均SINR (dB)');
    title('各基站平均SINR比较');
    grid on;

    subplot(1, 2, 2);
    coverage_0dB = [stats.coverage_ratio_0dB] * 100;
    coverage_5dB = [stats.coverage_ratio_5dB] * 100;
    bar(1:M, [coverage_0dB; coverage_5dB]');
    xlabel('基站索引');
    ylabel('覆盖率 (%)');
    title('各基站覆盖率比较');
    legend('SINR ≥ 0 dB', 'SINR ≥ 5 dB', 'Location', 'best');
    grid on;

    fprintf('\n修改完成！现在有 %d 张单独的SINR地图，每张对应一个基站。\n', M);

end