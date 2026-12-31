% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.



function [dy,Qc]=sub_vertical_pend_aug(t,y)
global g l Mr ya om m c ctheta

% 配位ベクトル %
q=[y(1);y(2);y(3)];

% 速度ベクトル %
v=[y(4);y(5);y(6)];

% 外力マトリクス %
Q=[0 -m*g -ctheta*v(3)]';

Fc=-c*[v(1);v(2);0];
Qall=Q+Fc;

%----------------------------------------
%----------------------------------------
% 拘束式 %

C=[q(1)-l*cos(q(3));
   q(2)-l*sin(q(3))-ya*sin(om*t)];

% ヤコビアンマトリクス %
Cq=[1 0  l*sin(q(3));
    0 1 -l*cos(q(3))];

Cqdq=[v(1)+l*v(3)*sin(q(3));
      v(2)-l*v(3)*cos(q(3))];

Cqdqq=[0 0 l*v(3)*cos(q(3));
       0 0 l*v(3)*sin(q(3))];

Cqdqqdq=[v(3)^2*l*cos(q(3));
         v(3)^2*l*sin(q(3))];

Cqt=[0 0 0;
     0 0 0];

Ct=[0;
    -om*ya*cos(om*t)];

Ctt=[0;
     om^2*ya*sin(om*t)];

% 加速度方程式 %
gamma=-(Cqdqq*v+2*Cqt*v+Ctt);

% バウムガルテの安定化法 %
alf=100;
beta=100;

bgamma=gamma-2*alf*(Cq*v+Ct)-beta^2*C;

Qc=-Cq'*inv(Cq*Mr*Cq')*(Cq*Mr*Q-bgamma);

dq=v;
dv=Mr*(Q+Qc);

dy=[dq;dv];
