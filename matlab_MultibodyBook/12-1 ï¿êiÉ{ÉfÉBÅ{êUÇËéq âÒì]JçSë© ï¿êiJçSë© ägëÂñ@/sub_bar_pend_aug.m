% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.
 
 
function [dy,Qc]=sub_bar_pend_aug(t,y)
global l1 l2 Mr m1 m2 g kts lts0 

% 配位ベクトル %
q=[y(1);y(2);y(3);y(4);y(5);y(6)];

% 速度ベクトル %
v=[y(7);y(8);y(9);y(10);y(11);y(12)];

R90=[cos(pi/2) -sin(pi/2);
	 sin(pi/2)  cos(pi/2)];

%***********************************
% 外力

r1=[q(1);q(2)];
A1=[ cos(q(3)) -sin(q(3));
	 sin(q(3))  cos(q(3))];
r_loc1k=[-l1;0];      %body1上でのばねの接続位置
d01=r1+A1*r_loc1k;

lts=norm(d01);

fts=-kts*(lts-lts0)*d01/lts;
nts=(R90*A1*r_loc1k)'*fts ;

Qts=[fts;nts; zeros(3,1)];

Qg1=[0;-m1*g;0];
Qg2=[0;-m2*g;0];
Qg=[Qg1;Qg2];

Q=Qg+Qts;

%***********************************
% 拘束式

C1=[q(1)-q(4)+l2*cos(q(6));
    q(2)-q(5)+l2*sin(q(6))];
C2=[q(2);
    sin(q(3))];
C=[C1;
   C2];


% ヤコビアンマトリクス %

Cq1=[1 0  0 -1  0 -l2*sin(q(6));
   	 0 1  0  0 -1  l2*cos(q(6))];
Cq2=[0 1  0          0  0 0;
   	 0 0  cos(q(3))  0  0 0];
Cq=[Cq1;
    Cq2];
   	
Ct=zeros(4,1);

Cqdq1=[v(1)-v(4)-l2*v(6)*sin(q(6));
       v(2)-v(5)+l2*v(6)*cos(q(6))];
Cqdq2=[v(2);
	   v(3)*cos(q(3))];
Cqdq=[Cqdq1;
      Cqdq2];

Cqt=zeros(4,6);
Ctt=zeros(4,1);

Cqdqq1=[0 0 0 0 0 -l2*v(6)*cos(q(6));
        0 0 0 0 0 -l2*v(6)*sin(q(6))];
Cqdqq2=[0 0 0               0 0 0;
		0 0 -v(3)*sin(q(3)) 0 0 0];
Cqdqq=[Cqdqq1;
       Cqdqq2];

% Acceleration equation 加速度方程式 %

gamma=-(Cqdqq*v+2*Cqt*v+Ctt);

%********************************
% バウムガルテの安定化法 %
alf=10;
beta=10;

% Acceleration equation using Baumragte's stabilization method
% Ct, Cqt, Ctt are omitted, so please add them when constraint is function of time t
bgamma=gamma-2*alf*(Cq*v)-beta^2*C;

Qc=-Cq'*inv(Cq*Mr*Cq')*(Cq*Mr*Q-bgamma);

dq=v;
dv=Mr*(Q+Qc);

dy=[dq;dv];
