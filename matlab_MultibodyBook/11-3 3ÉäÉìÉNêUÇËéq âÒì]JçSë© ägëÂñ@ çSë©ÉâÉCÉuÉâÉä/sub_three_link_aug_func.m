% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function [dy,Qc]=sub_three_link_aug_func(t,y)
global l1 l2 l3 d Mr m1 m2 m3 g 

% 配位ベクトル %
q=[y(1);y(2);y(3);y(4);y(5);y(6);y(7);y(8);y(9)];

% 速度ベクトル %
v=[y(10);y(11);y(12);y(13);y(14);y(15);y(16);y(17);y(18)];

%----------------------------------------
%----------------------------------------
% 拘束式 %

n=length(q);
nb=n/3;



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
n_locj=[-2*d;0];

[C2,C2q,C2t,C2qt,C2tt,C2qdqq]=func_rev_b2b(nb,ib,jb,q,v,n_loci,n_locj);


%----------------------------------------
% C3	rev		2&3

% 記入欄

ib=3;
jb=2;
n_loci=[l3;0];
n_locj=[-d;0];

[C3,C3q,C3t,C3qt,C3tt,C3qdqq]=func_rev_b2b(nb,ib,jb,q,v,n_loci,n_locj);


%----------------------------------------
% C4	rev		3&G

% 記入欄

ib=3;
n_loc   =[-l3;0];
n_ground=[d;0];

[C4,C4q,C4t,C4qt,C4tt,C4qdqq]=func_rev_b2G(nb,ib,q,v,n_loc,n_ground);

%***********************************
% 拘束式 %

C=[C1;
   C2;
   C3;
   C4];

% ヤコビアンマトリクス %

Cq=[C1q;
    C2q;
    C3q;
    C4q];

Ct=[C1t;
    C2t;
    C3t;
    C4t];

Cqt=[C1qt;
     C2qt;
     C3qt;
     C4qt];

Ctt=[C1tt;
     C2tt;
     C3tt;
     C4tt];

Cqdqq=[C1qdqq;
       C2qdqq;
       C3qdqq;
       C4qdqq];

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

