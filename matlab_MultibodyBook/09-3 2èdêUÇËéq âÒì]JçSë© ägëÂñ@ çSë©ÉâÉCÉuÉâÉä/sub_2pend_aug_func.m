% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

 
 
function [dy,Qc]=sub_2pend_aug_func(t,y)
global l1 l2 Mr m1 m2 g k1 k2 c1 c2 theta10
 
% 配位ベクトル %
q=[y(1);y(2);y(3);y(4);y(5);y(6)];

% 速度ベクトル %
v=[y(7);y(8);y(9);y(10);y(11);y(12)];
 
% 外力マトリクス %
Q=[0 -m1*g -k1*(q(3)-theta10)-c1*v(3)-k2*(q(3)-q(6))-c2*(v(3)-v(6)) 0 -m2*g -k2*(q(6)-q(3))-c2*(v(6)-v(3))]';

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
%func_rev_b2G.m参照．body1とground間の拘束式が返される.
%----------------------------------------
% C2	rev		1&2

% 記入欄

ib=1;
jb=2;
n_loci=[ l1;0];
n_locj=[-l2;0];

[C2,C2q,C2t,C2qt,C2tt,C2qdqq]=func_rev_b2b(nb,ib,jb,q,v,n_loci,n_locj);
%func_rev_b2b.m参照．body1とbody2間の拘束式が返される.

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
 
dq=v;

Qc=-Cq'*inv(Cq*Mr*Cq')*(Cq*Mr*Q-bgamma);
dv=Mr*(Q+Qc);

dy=[dq;dv];

