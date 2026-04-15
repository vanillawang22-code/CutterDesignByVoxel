%=====================================================
% updateProgress 函数
%=====================================================
% 【学者注】这是一个局部函数，应放置在脚本的末尾。
% 它用于在并行计算过程中安全地更新并显示进度条。
% 为了在并行环境中正确计数，它使用了 persistent 变量。
%-----------------------------------------------------

function updateProgress(num_total_samples, tic_total)   
    persistent processed_count_internal; % 使用持久变量在多次调用间保持计数值
    
    if isempty(processed_count_internal)
        processed_count_internal = 0;
    end
    
    processed_count_internal = processed_count_internal + 1;
    
    elapsed_time = toc(tic_total);
    avg_time_per_sample = elapsed_time / processed_count_internal;
    estimated_remaining = (num_total_samples - processed_count_internal) * avg_time_per_sample;
    
    % 为了避免刷屏，可以设置一个更新频率，例如每1%或每10个样本更新一次
    update_interval = max(1, floor(num_total_samples / 100)); % 每1%更新一次
    if mod(processed_count_internal, update_interval) == 0 || processed_count_internal == num_total_samples
        fprintf('    进度: %d / %d (%.1f%%) | 平均耗时: %.2fs/样本 | 预计剩余: %.1f分钟\n', ...
            processed_count_internal, num_total_samples, (processed_count_internal/num_total_samples)*100, ...
            avg_time_per_sample, estimated_remaining/60);
    end
    
    % 当所有任务都完成后，重置计数器，以便下次运行脚本时能重新开始
    if processed_count_internal >= num_total_samples
        clear processed_count_internal;
    end
end
