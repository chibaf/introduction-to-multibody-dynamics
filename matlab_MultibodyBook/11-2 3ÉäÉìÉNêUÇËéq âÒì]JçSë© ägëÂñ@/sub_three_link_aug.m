% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.



function [dy,Qc]=sub_three_link(t,y)
global l1 l2 l3 d Mr m1 m2 m3 g 

% 配位ベクトル %
q=[y(1);y(2);y(3);y(4);y(5);y(6);y(7);y(8);y(9)];

% 速度ベクトル %
v=[y(10);y(11);y(12);y(13);y(14);y(15);y(16);y(17);y(18)];

%***********************************
% 拘束式 %
C1=[q(1)- l1*cos(q(3));
    q(2)- l1*sin(q(3))];
C2=[q(4)-2*d*cos(q(6))-q(1)-l1*cos(q(3));
    q(5)-2*d*sin(q(6))-q(2)-l1*sin(q(3))];
C3=[q(4)-  d*cos(q(6))-q(7)-l3*cos(q(9));
    q(5)-  d*sin(q(6))-q(8)-l3*sin(q(9))];
C4=[q(7)- l3*cos(q(9))-d;
    q(8)- l3*sin(q(9))];

C=[C1;
   C2;
   C3;
   C4];

% ヤコビアンマトリクス %
Cq1=[ 1  0  l1*sin(q(3)) 0 0              0  0  0             0;
      0  1 -l1*cos(q(3)) 0 0              0  0  0             0];
Cq2=[-1  0  l1*sin(q(3)) 1 0  2*d*sin(q(6))  0  0             0;
      0 -1 -l1*cos(q(3)) 0 1 -2*d*cos(q(6))  0  0             0];
Cq3=[ 0  0            0  1 0    d*sin(q(6)) -1  0  l3*sin(q(9));
      0  0            0  0 1   -d*cos(q(6))  0 -1 -l3*cos(q(9))];
Cq4=[ 0  0            0  0 0              0  1  0  l3*sin(q(9));
      0  0            0  0 0              0  0  1 -l3*cos(q(9))];
Cq=[Cq1;
    Cq2;
    Cq3;
    Cq4];

Ct=zeros(8,1);

Cqdq1=[ v(1)+l1*v(3)*sin(q(3));
        v(2)-l1*v(3)*cos(q(3))];
Cqdq2=[-v(1)+l1*v(3)*sin(q(3))+v(4)+2*d*v(6)*sin(q(6));
       -v(2)-l1*v(3)*cos(q(3))+v(5)-2*d*v(6)*cos(q(6))];
Cqdq3=[ v(4)+ d*v(6)*sin(q(6))-v(7)+ l3*v(9)*sin(q(9));
        v(5)- d*v(6)*cos(q(6))-v(8)- l3*v(9)*cos(q(9))];
Cqdq4=[                        v(7)+ l3*v(9)*sin(q(9));
                               v(8)- l3*v(9)*cos(q(9))];
Cqdq=[Cqdq1;
      Cqdq2;
      Cqdq3;
      Cqdq4];

Cqt=zeros(8,9);
Ctt=zeros(8,1);

Cqdqq1=[0 0 l1*v(3)*cos(q(3)) 0 0                  0 0 0                  0;
        0 0 l1*v(3)*sin(q(3)) 0 0                  0 0 0                  0];
Cqdqq2=[0 0 l1*v(3)*cos(q(3)) 0 0 2*d*v(6)*cos(q(6)) 0 0                  0;
        0 0 l1*v(3)*sin(q(3)) 0 0 2*d*v(6)*sin(q(6)) 0 0                  0];
Cqdqq3=[0 0                 0 0 0   d*v(6)*cos(q(6)) 0 0  l3*v(9)*cos(q(9));
        0 0                 0 0 0   d*v(6)*sin(q(6)) 0 0  l3*v(9)*sin(q(9))];
Cqdqq4=[0 0                 0 0 0                  0 0 0  l3*v(9)*cos(q(9));
        0 0                 0 0 0                  0 0 0  l3*v(9)*sin(q(9))];
Cqdqq=[Cqdqq1;
       Cqdqq2;
       Cqdqq3;
       Cqdqq4];

% Acceleration equation 加速度方程式 %
gamma=-(Cqdqq*v+2*Cqt*v+Ctt);

%********************************

Q=[0;
   -m1*g;
   0;
   0;
   -m2*g;
   0;
   0;
   -m3*g;
   0];


%********************************
% バウムガルテの安定化法 %
alf=100;
beta=100;

% Acceleration equation using Baumragte's stabilization method
% Ct, Cqt, Ctt are omitted, so please add them when constraint is function of time t
bgamma=gamma-2*alf*(Cq*v)-beta^2*C;

Qc=-Cq'*inv(Cq*Mr*Cq')*(Cq*Mr*Q-bgamma);
dq=v;
dv=Mr*(Q+Qc);

dy=[dq;dv];

