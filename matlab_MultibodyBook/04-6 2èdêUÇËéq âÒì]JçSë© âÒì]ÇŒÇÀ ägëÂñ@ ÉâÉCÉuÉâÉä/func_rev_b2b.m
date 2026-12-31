% ソルバーで解くsubプログラムから呼ぶfunction プログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.



function [C,Cq,Ct,Cqt,Ctt,Cqdqq]=func_rev_b2b(nb,ib,jb,q,v,r_loci,r_locj)

%--------------------------------
% 90度回転のマトリックス

V=	[cos(pi/2) -sin(pi/2);
	 sin(pi/2)  cos(pi/2)];

%--------------------------------

n=nb*3;			% qのサイズ

%----------
% body i

i1=3*(ib-1)+1;
i2=3*(ib-1)+2;
i3=3*(ib-1)+3;

qi=q(i1:i3);
vi=v(i1:i3);
Ai=[ cos(qi(3)) -sin(qi(3));
	 sin(qi(3))  cos(qi(3))];

%----------
% body j

j1=3*(jb-1)+1;
j2=3*(jb-1)+2;
j3=3*(jb-1)+3;

qj=q(j1:j3);
vj=v(j1:j3);
Aj=[ cos(qj(3)) -sin(qj(3));
	 sin(qj(3))  cos(qj(3))];

%--------------------------------
% Constraint 拘束式

C_1=(qi(1:2)+Ai*r_loci);
C_2=(qj(1:2)+Aj*r_locj);

C=C_2-C_1;

%--------------------------------
% 拘束のヤコビマトリックス

Cq	=zeros(2,n);
Cqi	=zeros(2,n);
Cqj	=zeros(2,n);

Cqi(1:2,i1:i2)	=-eye(2);
Cqi(1:2,i3)		=-V*Ai*r_loci;

Cqj(1:2,j1:j2)	= eye(2);
Cqj(1:2,j3)		= V*Aj*r_locj;

Cq=Cqi+Cqj;

%--------------------------------
% 拘束の　Cqdqq

Cqdqq	=zeros(2,n);
Cqdqqi	=zeros(2,n);
Cqdqqj	=zeros(2,n);

Cqdqqi(1:2,i1:i2)=zeros(2,2);
Cqdqqi(1:2,i3)	= Ai*r_loci.*vi(3);

Cqdqqj(1:2,j1:j2)=zeros(2,2);
Cqdqqj(1:2,j3)	=-Aj*r_locj.*vj(3);

Cqdqq=Cqdqqi+Cqdqqj;

%--------------------------------
% 拘束の　Ct,Ctt,Cqt

Ct	=zeros(2,1);
Ctt	=zeros(2,1);
Cqt	=zeros(2,n);

%--------------------------------
