function tf = rects_overlap(A, B, tol)
% RECTS_OVERLAP 用分离轴定理（SAT）判断两个凸四边形（有向矩形）是否重叠
% 输入：
%   A, B : 4x2 角点矩阵（由 rect_corners 生成，逆时针顺序）
%   tol  : 容差 (m)，默认 0；|间隔| <= tol 时视为接触而非分离
% 输出：
%   tf : true 表示两个矩形有面积重叠
% 说明：
%   对两个矩形的 4 条边法线逐一投影，只要存在一个方向上的投影区间
%   完全不重叠，则两矩形分离；否则重叠。

if nargin < 3
    tol = 0;
end
tf = true;

% 收集两个矩形的 4 条边的法线（每条矩形取两条相邻边即可，共 4 条轴）
axes = zeros(4, 2);
for i = 1:2
    e = A(mod(i, 4) + 1, :) - A(i, :);      % 取 A 的前两条边
    axes(i, :) = [-e(2), e(1)];             % 法线 = 边向量旋转 90 度
end
for i = 1:2
    e = B(mod(i, 4) + 1, :) - B(i, :);      % 取 B 的前两条边
    axes(2 + i, :) = [-e(2), e(1)];
end

for k = 1:4
    ax = axes(k, :);
    nrm = norm(ax);
    if nrm < eps
        continue;
    end
    ax = ax / nrm;                           % 单位化投影轴
    pa = A * ax.';                           % A 的 4 个角点在该轴上的投影
    pb = B * ax.';
    % 投影区间 [min(pa), max(pa)] 与 [min(pb), max(pb)] 不相交 => 分离
    if (min(pa) >= max(pb) - tol) || (min(pb) >= max(pa) - tol)
        tf = false;
        return;
    end
end
end
