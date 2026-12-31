% ソルバーで解くsubプログラムから呼ぶfunction プログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.



function [Qrs]=func_rot_spring_damper_b2G(krs,crs,theta_s0,nb,ib,q,v,theta_loc_s ,theta_g,isign_rot_spring);

%--------------------------------

n	=nb*3;			% qのサイズ

i1	=3*(ib-1)+1;
i2	=3*(ib-1)+2;
i3	=3*(ib-1)+3;

qi	=q(i1:i3);
vi	=v(i1:i3);

theta_i0		=theta_g-theta_loc_s+isign_rot_spring*theta_s0;

delta_theta		=isign_rot_spring*(qi(3)-theta_i0);
d_delta_theta	=isign_rot_spring*(vi(3));

nrsi			=-krs*delta_theta-crs*d_delta_theta;
%--------------------------------

Qrs_i		=[zeros(2,1);nrsi];

Qrs			=zeros(n,1);
Qrs(i1:i3,1)=Qrs_i;
%--------------------------------
