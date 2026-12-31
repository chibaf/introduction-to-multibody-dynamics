% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.



function [q,v,a]=sub_mechanics_pend(q0,t)
global l theta10 theta1amp om

theta 	= theta10+theta1amp*sin(om*t);
dtheta	= theta1amp*om*cos(om*t);
ddtheta	=-theta1amp*om^2*sin(om*t);

q=q0;
eps=1e-5;

%*******************************************
% 変位を求める（ニュートンラプソン法）
%

n=length(q);

%***********************************************
% ニュートンラプソン法
% C(q)=0 => q_linear=Cq(q(k))(q-q(k))+C(q(k))
% q_linear=0, q=q(k)+Δq
% Cq(q(k))Δq+q(k)=0 => Δq=-Cq(q(k))^(-1)*C(q(k))
% 

for i=1:100

	C=[	q(1)-l*cos(q(3));
		q(2)-l*sin(q(3)); 
		q(3)-theta	% 駆動拘束
		]; 


	% ヤコビアンマトリクス %
	Cq=[1 0  l*sin(q(3));
		0 1 -l*cos(q(3));
		0 0 1];	%駆動拘束

	Del_q=-(Cq\C);
	
	q=q+Del_q';

	norm(C);

	if norm(C)<eps
		break
	end
end

%***********************************************
% 速度
% 速度方程式 η から解く

Ct = zeros(n,1);

Ct(n)=-dtheta;

eta=-Ct;

v=transpose(Cq\eta);

%***********************************************
% 加速度
% 加速度方程式から解く

Cqdq=[	v(1)+l*v(3)*sin(q(3));
		v(2)-l*v(3)*cos(q(3));
		v(3)];%駆動拘束

Cqdqq=[	0 0 l*v(3)*cos(q(3));
		0 0 l*v(3)*sin(q(3));
		0 0 0];%駆動拘束

Cqdqqdq=[v(3)^2*l*cos(q(3));
         v(3)^2*l*sin(q(3));
         0];


Cqt=zeros(n,n);

Ctt = zeros(n,1);
Ctt(n)=-ddtheta;

% 加速度方程式 %

gamma=-(Cqdqq*v'+2*Cqt*v'+Ctt);

a=transpose(Cq\gamma);
