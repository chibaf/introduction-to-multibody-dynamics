% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function [dy,Qc]=sub_pend_aug(t,y)
global l Mr Q

% 配位ベクトル %
q=[y(1);y(2);y(3)];

% velocity vector 速度ベクトル %
v=[y(4);y(5);y(6)];

% Constraint 拘束式
C=[q(1)-l*cos(q(3));
   q(2)-l*sin(q(3))];

% Jacobian matrix ヤコビアンマトリクス %
Cq=[1 0  l*sin(q(3));
    0 1 -l*cos(q(3))];

Ct=[0;
    0];


Cqdq=[v(1)+l*v(3)*sin(q(3));
      v(2)-l*v(3)*cos(q(3))];

Cqdqq=[0 0 l*v(3)*cos(q(3));
       0 0 l*v(3)*sin(q(3))];

Cqdqqdq=[v(3)^2*l*cos(q(3));
         v(3)^2*l*sin(q(3))];

Cqt=[0 0 0;
     0 0 0];

Ctt=[0;
     0];

% Acceleration equation 加速度方程式 %
gamma=-(Cqdqq*v+2*Cqt*v+Ctt);

% Baumragte's stabilization method バウムガルテの安定化法 %
alf =10;
beta=10;

% Acceleration equation using Baumragte's stabilization method
% Ct, Cqt, Ctt are omitted, so please add them when constraint is function of time t
bgamma=gamma-2*alf*(Cq*v+Ct)-beta^2*C;


Qc=-Cq'*inv(Cq*Mr*Cq')*(Cq*Mr*Q-bgamma);

dq=v;
dv=Mr*(Q+Qc);

dy=[dq;dv];
