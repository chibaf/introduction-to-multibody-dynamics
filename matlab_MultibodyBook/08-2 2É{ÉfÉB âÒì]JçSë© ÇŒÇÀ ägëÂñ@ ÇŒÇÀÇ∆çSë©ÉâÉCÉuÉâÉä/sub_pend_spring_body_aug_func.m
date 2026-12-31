% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.
 
 
function [dy,Qc]=sub_2pend_aug_func(t,y)

global l1 l2 Mr m1 m2 g kts cts lts0
 
% 配位ベクトル %
q=[y(1);y(2);y(3);y(4);y(5);y(6)];

% 速度ベクトル %
v=[y(7);y(8);y(9);y(10);y(11);y(12)];

n=length(q);
nb=n/3;
 
%----------------------------------------
%----------------------------------------
% 外力マトリクス %
Qg=[0 -m1*g 0 0 -m2*g 0]';

ib=1;  %body番号
jb=2;  %body番号
n_loci=[ l1;0];   %固定基準枠でのbodyiのばねの接続点までのベクトル(rGiA')
n_locj=[-l1;0];   %固定基準枠でのbodyjのばねの接続点までのベクトル(rGjB')
Qts=func_trans_spring_damper_b2b(kts,cts,lts0,nb,ib,jb,q,v,n_loci,n_locj);
%func_trans_spring_damper_b2b.mを参照．各々のパラメータを入力するとdAB等が計算され，Qs(3n×1)が返される．

Q=Qg+Qts; %全体の一般化外力=重力による外力＋ばねによる外力

%----------------------------------------
%----------------------------------------
% 拘束式 %
%グラウンドとbody1の拘束

ib=1;
n_loc=[-l1;0];   %body1の固定基準枠でのグラウンドとの接続位置
n_ground=[0;0]; %原点に接続

[C1,C1q,C1t,C1qt,C1tt,C1qdqq]=func_rev_b2G(nb,ib,q,v,n_loc,n_ground);
%func\rev_b2G.mを参照．各々のパラメータを入力すると拘束式が返される．


%----------------------------------------
%----------------------------------------

C=C1;
   
Cq=C1q;

Ct=C1t;

Cqt=C1qt;

Ctt=C1tt;

Cqdqq=C1qdqq;

Cqdqqdq=Cqdqq*v;

% Acceleration equation 加速度方程式 %
gamma=-(Cqdqq*v+2*Cqt*v+Ctt);
 
% バウムガルテの安定化法 %
alf=100;
beta=100;

% Acceleration equation using Baumragte's stabilization method
% Ct, Cqt, Ctt are omitted, so please add them when constraint is function of time t
bgamma=gamma-2*alf*(Cq*v)-beta^2*C;
 
dq=v;
Qc=-Cq'*inv(Cq*Mr*Cq')*(Cq*Mr*Q-bgamma);
dv=Mr*(Q+Qc);

dy=[dq;dv];

