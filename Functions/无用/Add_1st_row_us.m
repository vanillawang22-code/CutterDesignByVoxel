% 在矩阵上面加一行us的信息，该行元素全为us
function matrix_new = Add_1st_row_us(us,matrix_old)
row = size(matrix_old,2);
new_row = us * ones(1,row);
matrix_new = [new_row;matrix_old];
end