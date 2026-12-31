% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

function dy=sub_planar_rotating_bar(t,y)

global Mr fA nA

% 配位ベクトル %
 q=[y(1);y(2);y(3)];
% 速度ベクトル %
 v=[y(4);y(5);y(6)];

Q = [fA;nA];         %Q = [FA^T  nA^T]^T = [FA;nA]

dq = v;
dv = Mr*Q;

dy=[dq;dv];
