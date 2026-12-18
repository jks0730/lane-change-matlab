function C = rect_corners(cx, cy, len, wid, yaw)
% RECT_CORNERS 计算有向矩形（车辆/障碍）的 4 个角点在全局坐标系的坐标
% 输入：
%   cx, cy : 矩形几何中心位置 (m)
%   len    : 沿车身 x 方向的长度（车长）(m)
%   wid    : 沿车身 y 方向的宽度（车宽）(m)
%   yaw    : 航向角 (rad)，从全局 x 轴逆时针为正
% 输出：
%   C : 4x2 矩阵，按逆时针顺序的角点 [x, y]

h = len / 2;
w = wid / 2;
% 车身坐标系下的 4 个角点（逆时针：右前、右后、左后、左前）
local = [ h,  w;
          h, -w;
         -h, -w;
         -h,  w];
% 旋转矩阵：车身坐标 -> 全局坐标
c = cos(yaw);
s = sin(yaw);
R = [c, -s;
     s,  c];
C = local * R.' + [cx, cy];
end
