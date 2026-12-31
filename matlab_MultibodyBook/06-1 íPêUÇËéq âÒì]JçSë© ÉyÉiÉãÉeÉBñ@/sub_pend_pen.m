% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function dy=sub_pend_pen(t,y)

global l Mr Q kC

% 配位ベクトル %
q=[y(1);y(2);y(3)];
% 速度ベクトル %
v=[y(4);y(5);y(6)];

Cx=q(1)-l*cos(q(3));  %原点から端点までのベクトルrOC
Cy=q(2)-l*sin(q(3));  %原点から端点までのベクトルrOC

fCx=-kC*Cx;           %硬いばねによる力(ペナルティ法)
fCy=-kC*Cy;           %硬いばねによる力(ペナルティ法)

xC=-l*cos(q(3));      %重心から端点までのベクトルrGC
yC=-l*sin(q(3));      %重心から端点までのベクトルrGC

nC=xC*fCy-yC*fCx;     %重心回りのモーメント

fC=[fCx;fCy;nC];

dq =v;
dv=Mr*(Q+fC);

dy=[dq;dv];
