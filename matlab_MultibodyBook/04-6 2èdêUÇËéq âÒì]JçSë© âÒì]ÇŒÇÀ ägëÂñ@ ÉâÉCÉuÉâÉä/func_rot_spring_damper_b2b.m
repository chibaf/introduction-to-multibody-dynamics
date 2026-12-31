% ソルバーで解くsubプログラムから呼ぶfunction プログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.



function [Qrs]=func_rot_spring_damper_b2b(krs,crs,theta_s0,nb,ib,jb,q,v,theta_loc_si ,theta_loc_sj);

%--------------------------------
V	=[cos(pi/2) -sin(pi/2);
	  sin(pi/2)  cos(pi/2)];

%--------------------------------

n=nb*3;			% qのサイズ

i1=3*(ib-1)+1;
i2=3*(ib-1)+2;
i3=3*(ib-1)+3;

qi=q(i1:i3);
vi=v(i1:i3);

j1=3*(jb-1)+1;
j2=3*(jb-1)+2;
j3=3*(jb-1)+3;

qj=q(j1:j3);
vj=v(j1:j3);

%--------------------------------

theta_i0_j0=theta_s0-(theta_loc_si-theta_loc_sj);

delta_theta		=(qi(3)-qj(3))-theta_i0_j0;
d_delta_theta	=(vi(3)-vj(3));

nrsi	=-krs*delta_theta-crs*d_delta_theta;
nrsj	=-nrsi;

%--------------------------------

Qrs_ii=[zeros(2,1);nrsi];
Qrs_jj=[zeros(2,1);nrsj];

Qrs			=zeros(n,1);
Qrs_i		=zeros(n,1);
Qrs_j		=zeros(n,1);

Qrs_i(i1:i3,1)=Qrs_ii;
Qrs_j(j1:j3,1)=Qrs_jj;

Qrs			=Qrs_i+Qrs_j;
%--------------------------------
