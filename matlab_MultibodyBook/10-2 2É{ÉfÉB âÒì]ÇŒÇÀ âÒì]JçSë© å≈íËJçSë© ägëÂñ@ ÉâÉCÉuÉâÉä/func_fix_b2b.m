% ソルバーで解くsubプログラムから呼ぶfunction プログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function [C,Cq,Ct,Cqt,Ctt,Cqdqq]=func_fix_b2b(nb,ib,jb,q,v,n_loci,n_locj,thetai2j_loc)

%
% nb 	系のボディ数
% ib,jb	拘束を考えているボディの番号
% q 	系全体の一般化座標ベクトル
% v 	系全体の速度ベクトル
% n_loci ib番目のボディの局所座標系で表した拘束点の座標（x,y）
% n_locj jb番目のボディの局所座標系で表した拘束点の座標（x,y）
% del_thetai2j ib番目のボディ座標で見たjb番目のボディの拘束姿勢（θ）

%--------------------------------

R90=[cos(pi/2) -sin(pi/2);
	 sin(pi/2)  cos(pi/2)];

%--------------------------------

n=nb*3;			% qのサイズ

i1=3*(ib-1)+1;
i2=3*(ib-1)+2;
i3=3*(ib-1)+3;

qi=q(i1:i3);
vi=v(i1:i3);
Ai=[ cos(qi(3)) -sin(qi(3));
	 sin(qi(3))  cos(qi(3))];


j1=3*(jb-1)+1;
j2=3*(jb-1)+2;
j3=3*(jb-1)+3;

qj=q(j1:j3);
vj=v(j1:j3);
Aj=[ cos(qj(3)) -sin(qj(3));
	 sin(qj(3))  cos(qj(3))];

%--------------------------------

% Constraint fix b2b

C_1=(qi(1:2)+Ai*n_loci);
C_2=(qj(1:2)+Aj*n_locj);

C(1:2,1)=C_2-C_1;
C(3,1)	=qj(3)-(qi(3)+thetai2j_loc);

%--------------------------------

% ヤコビアンマトリクス %

Cq=zeros(3,n);

Cq(1:2,i1:i2)	=-eye(2);
Cq(1:2,i3)		=-R90*Ai*n_loci;
Cq(3,i3)		=-1;

Cq(1:2,j1:j2)	= eye(2);
Cq(1:2,j3)		= R90*Aj*n_locj;
Cq(3,j3)		= 1;

%--------------------------------

Cqdq=Cq*v;

%--------------------------------

Cqdqq=zeros(3,n);

Cqdqq(1:2,j1:j2)=zeros(2,2);
Cqdqq(1:2,j3)	=-Aj*n_locj.*vj(3);

Cqdqq(1:2,i1:i2)=zeros(2,2);
Cqdqq(1:2,i3)	= Ai*n_loci.*vi(3);

%--------------------------------

Ct=zeros(3,1);

%--------------------------------

Cqt=zeros(3,n);

%--------------------------------

Ctt=zeros(3,1);

%--------------------------------
