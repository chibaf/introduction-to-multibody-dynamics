% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.
 
 
function [dy,Qc]=sub_pend_of_2fixedbodies_aug_func(t,y)
global l1 l2 Mr m1 m2 g krs crs isign_rot_spring theta_s0 theta_g theta_loc_s theta_loc_si theta_loc_sj  thetai2j_loc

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


% 回転ばね 1&G
% Rotational Spring and damper force 1&G

i_spring=1;

ib=1;
isign_rot_spring=1;
[Qrs1]=func_rot_spring_damper_b2G(krs(i_spring),crs(i_spring),theta_s0(i_spring),nb,ib,q,v,theta_loc_s(i_spring) ,theta_g,isign_rot_spring);
%func_rot_spring_damper_b2G.m参照．各々パラメータを入力するとbody1-ground間のばね，ダンパによる外力Qrs1が返される
Q=Q+Qrs1;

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
%func_rev_b2G.m参照．各々パラメータを入力するとbody1とグラウンド間の拘束式が返される
%----------------------------------------
% C2	fix		1&2

% 記入欄

ib=1;
jb=2;
n_loci=[ l1;0];
n_locj=[-l2;0];

[C2,C2q,C2t,C2qt,C2tt,C2qdqq]=func_fix_b2b(nb,ib,jb,q,v,n_loci,n_locj,thetai2j_loc);
%func_fix_b2b.m参照．各々パラメータを入力するとbody1,2間の拘束式が返される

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

