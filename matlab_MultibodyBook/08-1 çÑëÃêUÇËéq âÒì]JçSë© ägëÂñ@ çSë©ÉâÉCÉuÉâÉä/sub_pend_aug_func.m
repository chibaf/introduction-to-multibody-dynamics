% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.



function [dy,Qc]=sub_pend_aug_func(t,y)
global l Mr Q

% 配位ベクトル %
q=[y(1);y(2);y(3)];

% velocity vector 速度ベクトル %
v=[y(4);y(5);y(6)];

n=length(q);
nb=n/3;

%------------------------------------------------
% Constraint  rev  1&G

ib=1;

n_loc=[-l;0];
n_ground=[0;0];%全体基準枠でのground側の拘束位置（基本は[0;0])

[C,Cq,Ct,Cqt,Ctt,Cqdqq]=func_rev_b2G(nb,ib,q,v,n_loc,n_ground);
%func_rev_b2G.mを参照.nb(body数),ib(どこの拘束か．Gとbody1ならib=1),q,v,n_loc(固定基準枠での拘束位置までのベクトル),
%n_ground(ground側の全体基準枠での拘束位置までのベクトル)を入力すると，C,Cq,Ct,Cqt,Ctt,Cqdqqが返される

%------------------------------------------------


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
