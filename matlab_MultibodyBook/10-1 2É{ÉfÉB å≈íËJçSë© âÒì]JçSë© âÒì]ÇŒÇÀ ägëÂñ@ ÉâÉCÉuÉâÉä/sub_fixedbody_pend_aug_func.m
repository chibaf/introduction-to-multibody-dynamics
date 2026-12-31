% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

 
 
function [dy,Qc]=sub_fixedbody_pend_aug_func(t,y)
global l1 l2 Mr m1 m2 g krs crs isign_rot_spring theta_s0 theta_g theta_loc_s theta_loc_si theta_loc_sj

% 配位ベクトル %
q=[y(1);y(2);y(3);y(4);y(5);y(6)];

% 速度ベクトル %
v=[y(7);y(8);y(9);y(10);y(11);y(12)];

n=length(q);
nb=n/3;

%----------------------------------------
%----------------------------------------
% 外力マトリクス %

% 重力

Q1g=[0 -m1*g 0]';
Q2g=[0 -m2*g 0]';
Q=[Q1g;Q2g];


% 回転ばね 1&2
% Rotational Spring and damper force 1&2

i_spring=1;

ib=1;
jb=2;

[Qrs2]=func_rot_spring_damper_b2b(krs(i_spring),crs(i_spring),theta_s0(i_spring),nb,ib,jb,q,v,theta_loc_si(i_spring) ,theta_loc_sj(i_spring));
%func_rot_spring_damper_b2b.m参照．各々パラメータを入力するとbody1,2間のばね，ダンパによる外力Qrs2が返される
Q=Q+Qrs2;


%----------------------------------------
%----------------------------------------
% 拘束式 %

n=length(q);
nb=n/3;

C=zeros(2,n);

%----------------------------------------
% C1	fix		1&G

% 記入欄

ib=1;
n_loc=[-l1;0];
q_ground=[1;1;pi/4];

[C1,C1q,C1t,C1qt,C1tt,C1qdqq]=func_fix_b2G(nb,ib,q,v,n_loc,q_ground);
%func_fix_b2G.m参照．各々パラメータを入力するとbody1とグラウンド間の拘束式が返される
%
% nb 	系のボディ数
% ib 	拘束を考えているボディの番号
% q 	系全体の一般化座標ベクトル
% v 	系全体の速度ベクトル
% n_loc ib番目のボディの局所座標系で表した拘束点の座標（x,y）
% q_ground 全体座標系で表したグラウンド側の拘束点の座標と姿勢（x,y,θ）


%----------------------------------------
% C2	rev		1&2

% 記入欄

ib=1;
jb=2;
n_loci=[ l1;0];
n_locj=[-l2;0];

[C2,C2q,C2t,C2qt,C2tt,C2qdqq]=func_rev_b2b(nb,ib,jb,q,v,n_loci,n_locj);
%func_rev_b2b.m参照．各々パラメータを入力するとbody1,2間の拘束式が返される

%----------------------------------------
%----------------------------------------

C=[C1;
   C2];
   
%------------------

Cq=[C1q;
    C2q];


Ct=[C1t;
    C2t];

Cqt=[C1qt;
     C2qt];

Ctt=[C1tt;
     C2tt];

Cqdqq=[ C1qdqq;
		C2qdqq];

Cqdqqdq=Cqdqq*v;

% Acceleration equation 加速度方程式 %
gamma=-(Cqdqq*v+2*Cqt*v+Ctt);
 
% バウムガルテの安定化法 %
%alf=10;
%beta=10;
alf=100;
beta=100;

% Acceleration equation using Baumragte's stabilization method
% Ct, Cqt, Ctt are omitted, so please add them when constraint is function of time t
bgamma=gamma-2*alf*(Cq*v)-beta^2*C;
 
Qc=-Cq'*inv(Cq*Mr*Cq')*(Cq*Mr*Q-bgamma);

dq=v;
dv=Mr*(Q+Qc);

dy=[dq;dv];

