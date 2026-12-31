% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.



function xdot=sub_rotatingdisk_pen(t,x)
global l Mr m c g R10 om kC

% 速度ベクトル %
dq=[x(4);x(5);x(6)];

% 外力マトリクス %
Q=[0 -m*g -c*(x(6)-om)]';


xC=R10*cos(om*t);	% メイン円板のCPVA取り付け点
yC=R10*sin(om*t);

Cx=x(1)-l*cos(x(3))-xC;
Cy=x(2)-l*sin(x(3))-yC;

fCx=-kC*Cx;
fCy=-kC*Cy;

xC=-l*cos(x(3));
yC=-l*sin(x(3));

MC=xC*fCy-yC*fCx;

fC=[fCx;fCy;MC];

ddq=Mr*(Q+fC);

xdot=[dq;ddq];
