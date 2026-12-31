% ソルバーで解くsubプログラムから呼ぶfunction プログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function [C,Cq,Ct,Cqt,Ctt,Cqdqq]=func_fix_b2G(nb,ib,q,v,r_loc,q_ground)

% 入力
% 
% nb 	系のボディ数
% ib 	拘束を考えているボディの番号
% q 	系全体の一般化座標ベクトル
% v 	系全体の速度ベクトル
% r_loc ib番目のボディの局所座標系で表した拘束点の座標（x,y）
% q_ground 全体座標系で表したグラウンド側の拘束点の座標と姿勢（x,y,θ）
%
% 出力
%
% 拘束 C
% 拘束 の ヤコビマトリックス Cq
% 拘束 の Ct,Cqt,Ctt
% 拘束 の Cqdqq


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

Crev	=q_C(1:2)+A*r_loc-q_ground(1:2);
Cang	=q_C(3)-q_ground(3);

C=[Crev;Cang];

%--------------------------------
% 拘束のヤコビマトリックス

Cq	=zeros(3,n);
Cqi	=zeros(3,3);

Cqi(1:2,1:2)	=eye(2);
Cqi(1:2,3)		=V*A*r_loc;
Cqi(3,3)		=1;

Cq(:,i1:i3)	=Cqi;

%--------------------------------
% 拘束の　Cqdqq

Cqdqq	=zeros(3,n);
Cqdqqi	=zeros(3,3);

Cqdqqi(1:2,3)	=-A*r_loc.*v_C(3);

Cqdqq(:,i1:i3)	=Cqdqqi;

%--------------------------------
% 拘束の　Ct,Ctt,Cqt

Ct	=zeros(3,1);
Ctt	=zeros(3,1);
Cqt	=zeros(3,n);

%--------------------------------
