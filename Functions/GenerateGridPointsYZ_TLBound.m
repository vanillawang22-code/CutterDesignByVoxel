function grid_points = GenerateGridPointsYZ_TLBound(y_min, y_max, num_y, z_upper, num_z, tl_points, dz_margin)
if nargin < 7 || isempty(dz_margin)
    dz_margin = 0;
end

zone = tl_points.zone;
if iscell(zone) || isstring(zone) || ischar(zone)
    zone_s = string(zone);
else
    zone_s = string(zone);
end

mask = zone_s == "TL";
tl_y = double(tl_points.y(mask));
tl_z = double(tl_points.z(mask));

valid = isfinite(tl_y) & isfinite(tl_z);
tl_y = tl_y(valid);
tl_z = tl_z(valid);

if isempty(tl_y)
    error('TL 点为空：请确认 tl_points.zone 中存在 "TL"。');
end

[tl_y_sorted, order] = sort(tl_y(:));
tl_z_sorted = tl_z(order);

[tl_y_unique, ~, g] = unique(tl_y_sorted, 'stable');
tl_z_min = accumarray(g, tl_z_sorted, [], @min);

y_array = linspace(y_min, y_max, num_y);
z_upper = double(z_upper);

grid_points = zeros(num_y * num_z, 2);
k = 0;
for iy = 1:numel(y_array)
    yv = double(y_array(iy));
    z_low = interp1(tl_y_unique, tl_z_min, yv, 'linear', 'extrap') + double(dz_margin);
    z_array = linspace(z_low, z_upper, num_z);
    for iz = 1:numel(z_array)
        k = k + 1;
        grid_points(k, :) = [yv, double(z_array(iz))];
    end
end
end

