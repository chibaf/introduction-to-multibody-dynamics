% ソルバーで解くsubプログラムから呼ぶfunction プログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function [Qts]=func_trans_spring_damper_b2b(kts,cts,lts0,nb,ib,jb,q,v,n_loci,n_locj)

%--------------------------------
V	=[cos(pi/2) -sin(pi/2);
	  sin(pi/2)  cos(pi/2)];

%--------------------------------

n	=nb*3;			% qのサイズ

i1	=3*(ib-1)+1;
i2	=3*(ib-1)+2;
i3	=3*(ib-1)+3;

qi	=q(i1:i3);
vi	=v(i1:i3);
Ai	=[cos(qi(3)) -sin(qi(3));
	  sin(qi(3))  cos(qi(3))];

rA	=eye(2)*qi(1:2)+Ai*n_loci;
drA	=eye(2)*vi(1:2)+V*Ai*n_loci.*vi(3);

j1	=3*(jb-1)+1;
j2	=3*(jb-1)+2;
j3	=3*(jb-1)+3;

qj	=q(j1:j3);
vj	=v(j1:j3);
Aj	=[cos(qj(3)) -sin(qj(3));
	  sin(qj(3))  cos(qj(3))];

rB	=eye(2)*qj(1:2)+Aj*n_locj;
drB	=eye(2)*vj(1:2)+V*Aj*n_locj.*vj(3);

dAB		=rB-rA;
d_dAB	=drB-drA;

%--------------------------------
l		=sqrt(dAB'*dAB);
del_l	=l-lts0;

dl	=dAB'*d_dAB./l;
%--------------------------------

fts		=kts*del_l+cts*dl;

vec_ftsi=fts*(dAB./l);
vec_ftsj=-vec_ftsi;
%--------------------------------
ntsi	=(V*Ai*n_loci)'*vec_ftsi;
ntsj	=(V*Aj*n_locj)'*vec_ftsj;
%--------------------------------

Qts_i=[vec_ftsi;ntsi];
Qts_j=[vec_ftsj;ntsj];

Qts	=zeros(n,1);
Qts(i1:i3)=Qts(i1:i3)+Qts_i
Qts(j1:j3)=Qts(j1:j3)+Qts_j;
%--------------------------------
