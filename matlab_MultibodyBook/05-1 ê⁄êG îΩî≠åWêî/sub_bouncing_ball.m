% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.



function xdot=sub_bouncing_ball(t,y)
global res Mr Q

% 速度ベクトル %
dq=[y(3);y(4)];

ddq=Mr*Q;

xdot=[dq;ddq];
