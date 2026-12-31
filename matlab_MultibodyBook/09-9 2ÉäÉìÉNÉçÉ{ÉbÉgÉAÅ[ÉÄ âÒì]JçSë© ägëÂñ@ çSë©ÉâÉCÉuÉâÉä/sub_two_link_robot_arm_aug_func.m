% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.
 
 
function [dy,Qc]=sub_two_link_robot_arm_aug_func(t,y)
global l1 l2 Mr m1 m2 g km cm om B A err_i_1 err_i_2 im
% 配位ベクトル %
q=[y(1);y(2);y(3);y(4);y(5);y(6)];

% 速度ベクトル %
v=[y(7);y(8);y(9);y(10);y(11);y(12)];

%********************************
% 運動指令
theta_r1 = 30*pi/180 +  A*sin(om*t);
theta_r2 = asin( (B-2*l1*sin(theta_r1)) / (2*l2) );

dtheta_r1 = A*om*cos(om*t);
dtheta_r2 = -(A*l1*om*cos(om*t)*cos(pi/6 + A*sin(om*t)))/(l2*(1 - (B - 2*l1*sin(pi/6 + A*sin(om*t)))^2/(4*l2^2))^(1/2));

%********************************
err_i_1 = (q(3)-theta_r1)*0.04 + err_i_1;
err_i_2 = (q(6)-theta_r2)*0.04 + err_i_2;

n1m = -km*(q(3)-theta_r1) - cm*(v(3)-dtheta_r1) - im*err_i_1;
n2m = -km*(q(6)-theta_r2) - cm*(v(6)-dtheta_r2) - im*err_i_2;

% 外力マトリクス %
Q=[0 -m1*g n1m-n2m 0 -m2*g n2m]';

%----------------------------------------
%----------------------------------------
% 拘束式 %

n=length(q);
nb=n/3;

C=zeros(2,n);

%----------------------------------------
% C1	rev		1&G

% 記入欄

ib=1;
n_loc=[-l1;0];
n_ground=[0;0];

[C1,C1q,C1t,C1qt,C1tt,C1qdqq]=func_rev_b2G(nb,ib,q,v,n_loc,n_ground);


%----------------------------------------
% C2	rev		1&2

% 記入欄

ib=1;
jb=2;
n_loci=[ l1;0];
n_locj=[-l2;0];

[C2,C2q,C2t,C2qt,C2tt,C2qdqq]=func_rev_b2b(nb,ib,jb,q,v,n_loci,n_locj);


%----------------------------------------
%----------------------------------------

C=[C1;
   C2];
   
%------------------

Cq=[C1q;
    C2q];


Ct=zeros(length(C(:,1)),1);

Cqt=zeros(length(C(:,1)),n);

Ctt=zeros(length(C(:,1)),1);

Cqdqq=[ C1qdqq;
		C2qdqq];

Cqdqqdq=Cqdqq*v;

% Acceleration equation 加速度方程式 %
gamma=-(Cqdqq*v+2*Cqt*v+Ctt);


% バウムガルテの安定化法 %
alf=0;
beta=0;
alf=100;
beta=100;

% Acceleration equation using Baumragte's stabilization method
% Ct, Cqt, Ctt are omitted, so please add them when constraint is function of time t
bgamma=gamma-2*alf*(Cq*v)-beta^2*C;

Qc=-Cq'*inv(Cq*Mr*Cq')*(Cq*Mr*Q-bgamma);

dq=v;
dv=Mr*(Q+Qc);

dy=[dq;dv];
