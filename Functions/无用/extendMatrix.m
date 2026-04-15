function newMatrix = extendMatrix(originalMatrix, numNewRows, value)
    % 获取原矩阵的大小
    [numRows, numCols] = size(originalMatrix);
    
    % 直接为新行赋值，扩展矩阵
    newMatrix = originalMatrix;

    newMatrix(numRows + numNewRows,:) = value;
end