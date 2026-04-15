function var = AutoLoadVar(filename)
% AutoLoadVar 自动加载 MAT 文件中的唯一变量并返回其值
% 
% 用法：
%   var = AutoLoadVar(filename)
% 
% 输入参数：
%   filename : 字符串，MAT 文件路径，例如 'data_50_50.mat'
% 
% 输出参数：
%   var      : 文件中唯一变量的内容
% 
% 注意：
%   - 若文件中包含多个变量，将报错提示用户手动处理
%   - 适用于自动加载结构化命名的数据变量，如面齿轮齿面点集、theta_s、phi_s 等

    S = load(filename);              % 加载为结构体
    varNames = fieldnames(S);        % 获取变量名

    if length(varNames) ~= 1
        error('文件 %s 中变量数量不为1，无法自动识别', filename);
    end

    var = S.(varNames{1});          % 提取该唯一变量内容
end
