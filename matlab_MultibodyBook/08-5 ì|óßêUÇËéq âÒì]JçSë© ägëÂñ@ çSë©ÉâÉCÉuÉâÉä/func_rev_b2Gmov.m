% ソルバーで解くsubプログラムから呼ぶfunction プログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.



function [C,Cq,Ct,Cqt,Ctt,Cqdqq]=func_rev_b2G(nb,ib,q,v,r_loc,r_ground,dr_ground,ddr_ground)

%--------------------------------
% 90度回転のマトリックス

V	=[cos(pi/2) -sin(pi/2);
	  sin(pi/2)  cos(pi/2)];

%--------------------------------

n=nb*3;			% qのサイズ

%----------
% body i

i1=3*(ib-1)+1;
i2=3*(ib-1)+2;
i3=3*(ib-1)+3;

q_C=q(i1:i3);
v_C=v(i1:i3);

A=[ cos(q_C(3)) -sin(q_C(3));
	sin(q_C(3))  cos(q_C(3))];

%--------------------------------
% Constraint 拘束式

C=eye(2)*q_C(1:2)+A*r_loc-r_ground;

%--------------------------------
% 拘束のヤコビマトリックス

Cq	=zeros(2,n);
Cqi	=zeros(2,2);

Cqi(:,1:2)	=eye(2);
Cqi(:,3)	=V*A*r_loc;

Cq(:,i1:i3)	=Cqi;

%--------------------------------
% 拘束の　Cqdqq

Cqdqq=zeros(2,n);
Cqdqq(:,i1:i2)=zeros(2,2);
Cqdqq(:,i3)	=-A*r_loc.*v_C(3);

%--------------------------------
% 拘束の　Ct,Ctt,Cqt

Ct =-dr_ground;
Ctt=-ddr_ground;

Cqt=zeros(2,n);

%--------------------------------
