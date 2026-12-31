% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

 
 
function [dy,Qc]=sub_2pend_aug(t,y)
global l1 l2 Mr m1 m2 g krs1 krs2 crs1 crs2 theta_g
 
% 配位ベクトル %
q=[y(1);y(2);y(3);y(4);y(5);y(6)];

% 速度ベクトル %
v=[y(7);y(8);y(9);y(10);y(11);y(12)];
 
% 外力マトリクス %
Q=[0 -m1*g -krs1*(q(3)-theta_g)-crs1*v(3)-krs2*(q(3)-q(6))-crs2*(v(3)-v(6)) 0 -m2*g -krs2*(q(6)-q(3))-crs2*(v(6)-v(3))]';

% 拘束式 %
C=[q(1)-l1*cos(q(3));
   q(2)-l1*sin(q(3));
   q(4)-l2*cos(q(6))-q(1)-l1*cos(q(3));
   q(5)-l2*sin(q(6))-q(2)-l1*sin(q(3))];

% ヤコビアンマトリクス %
Cq=[1  0  l1*sin(q(3)) 0 0 0;
    0  1 -l1*cos(q(3)) 0 0 0;
   -1  0  l1*sin(q(3)) 1 0  l2*sin(q(6));
    0 -1 -l1*cos(q(3)) 0 1 -l2*cos(q(6))];

Ct=zeros(4,1);

Cqdq=[v(1)+l1*v(3)*sin(q(3));
      v(2)-l1*v(3)*cos(q(3));
     -v(1)+l1*v(3)*sin(q(3))+v(4)+l2*v(6)*sin(q(6));
     -v(2)-l1*v(3)*cos(q(3))+v(5)-l2*v(6)*cos(q(6))];

Cqt=zeros(4,6);

Ctt=zeros(4,1);

Cqdqq=[0  0  l1*v(3)*cos(q(3)) 0 0 0;
       0  0  l1*v(3)*sin(q(3)) 0 0 0;
       0  0  l1*v(3)*cos(q(3)) 0 0 l2*v(6)*cos(q(6));
       0  0  l1*v(3)*sin(q(3)) 0 0 l2*v(6)*sin(q(6))];

Cqdqqdq=[l1*v(3)^2*sin(q(3));
         l1*v(3)^2*cos(q(3));
         l1*v(3)^2*sin(q(3))+l2*v(6)^2*sin(q(6));
         l1*v(3)^2*cos(q(3))+l2*v(6)^2*cos(q(6))];

% Acceleration equation 加速度方程式 %
gamma=-(Cqdqq*v+2*Cqt*v+Ctt);
 
% バウムガルテの安定化法 %
alf=200;
beta=200;

% Acceleration equation using Baumragte's stabilization method
% Ct, Cqt, Ctt are omitted, so please add them when constraint is function of time t
bgamma=gamma-2*alf*(Cq*v)-beta^2*C;
 
Qc=-Cq'*inv(Cq*Mr*Cq')*(Cq*Mr*Q-bgamma);

dq=v;
dv=Mr*(Q+Qc);

dy=[dq;dv];

