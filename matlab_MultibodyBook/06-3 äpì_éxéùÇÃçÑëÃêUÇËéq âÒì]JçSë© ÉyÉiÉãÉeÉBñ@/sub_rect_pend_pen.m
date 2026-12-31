% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function dy=sub_rect_pend_pen(t,y)

global l l2 Mr Q kC

% 配位ベクトル %
q=[y(1);y(2);y(3)];

% velocity vector 速度ベクトル %
v=[y(4);y(5);y(6)];

Cx=q(1)-l2*cos(q(3));
Cy=q(2)-l2*sin(q(3));

fCx=-kC*Cx;
fCy=-kC*Cy;

xC=-l2*cos(q(3));
yC=-l2*sin(q(3));

nC=xC*fCy-yC*fCx;

fC=[fCx;fCy;nC];

dq=v;
dv=Mr*(Q+fC);

dy=[dq;dv];
