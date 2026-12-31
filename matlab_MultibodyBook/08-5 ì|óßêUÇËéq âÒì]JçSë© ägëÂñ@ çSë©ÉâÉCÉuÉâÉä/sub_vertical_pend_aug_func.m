% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.
 
 
function [dy,Qc]=sub_vertical_pend_aug_func(t,y)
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

n=length(q);
nb=n/3;

C=zeros(2,n);

%----------------------------------------
% C1	rev		1&G

% 記入欄

ib=1;
n_loc=[-l;0];
n_ground=[0;ya*sin(om*t)];
dn_ground=[0;om*ya*cos(om*t)];
ddn_ground=[0;-om^2*ya*sin(om*t)];

[C1,C1q,C1t,C1qt,C1tt,C1qdqq]=func_rev_b2Gmov(nb,ib,q,v,n_loc,n_ground,dn_ground,ddn_ground);

%----------------------------------------
%----------------------------------------

C=C1;
Cq=C1q;
Ct=C1t;
Cqt=C1qt;
Ctt=C1tt;
Cqdqq=C1qdqq;
Cqdqqdq=Cqdqq*v;

% 加速度方程式の右辺
gamma=-(Cqdqq*v+2*Cqt*v+Ctt);
 
% 加速度方程式の右辺（バウムガルテの安定化法）

alf=100;
beta=100;

bgamma=gamma-2*alf*(Cq*v+Ct)-beta^2*C;

Qc=-Cq'*inv(Cq*Mr*Cq')*(Cq*Mr*Q-bgamma);

dq=v;
dv=Mr*(Q+Qc);

dy=[dq;dv];

