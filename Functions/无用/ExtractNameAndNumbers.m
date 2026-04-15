function [d1, d2] = ExtractNameAndNumbers(filePath)
% ExtractNameAndNumbers 从 .mat 文件路径中提取主文件名中的尾部两个数字
% 
% 用法：
%   [d1, d2] = ExtractNameAndNumbers(filePath)
% 
% 输入参数：
%   filePath : 字符串，包含 .mat 文件路径，例如 'FgToothface_intergration_50_50.mat'
% 
% 输出参数：
%   d1, d2   : 主文件名中的最后两个数字（数值类型）

    % 去除路径与扩展名，得到主文件名
    [~, nameOnly, ~] = fileparts(filePath);

    % 正则提取所有数字部分
    tokens = regexp(nameOnly, '\d+', 'match');

    if length(tokens) < 2
        error('文件名 "%s" 中未找到两个及以上数字！', nameOnly);
    end

    % 提取最后两个数字并转为数值
    d1 = str2double(tokens{end-1});
    d2 = str2double(tokens{end});
end