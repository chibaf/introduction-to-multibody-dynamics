% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function [dy,fC]=sub_Inverted_pendulum_penalty(t,y)
global l Mr kC om ya c c3 m g

% 配位ベクトル %
q=[y(1);y(2);y(3)];

% velocity vector %
v=[y(4);y(5);y(6)];

Q=[0 -m*g -c3*v(3)]'-c*[v(1) v(2) 0]';

xC=0;
yC=ya*cos(om*t);

Cx=q(1)-l*cos(q(3))-xC;
Cy=q(2)-l*sin(q(3))-yC;

fCx=-kC*Cx;
fCy=-kC*Cy;

xC=-l*cos(q(3));
yC=-l*sin(q(3));

MC=xC*fCy-yC*fCx;

fC=[fCx;fCy;MC];

dq=v;
dv=Mr*(Q+fC);

dy=[dq;dv];
