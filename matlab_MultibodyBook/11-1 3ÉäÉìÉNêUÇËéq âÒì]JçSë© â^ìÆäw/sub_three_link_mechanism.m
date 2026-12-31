% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.



function [q,v,a]=sub_three_link_mechanism(q0,t);

global l1 l2 l3 d om theta10 theta1amp

theta=theta10+theta1amp*sin(om*t);
dtheta=theta1amp*om*cos(om*t);
ddtheta=-theta1amp*om^2*sin(om*t);

q=q0;
eps=1e-10;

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

% 拘束式 %
C1=[q(1)- l1*cos(q(3));
    q(2)- l1*sin(q(3))];
C2=[q(4)-2*d*cos(q(6))-q(1)-l1*cos(q(3));
    q(5)-2*d*sin(q(6))-q(2)-l1*sin(q(3))];
C3=[q(4)-  d*cos(q(6))-q(7)-l3*cos(q(9));
    q(5)-  d*sin(q(6))-q(8)-l3*sin(q(9))];
C4=[q(7)- l3*cos(q(9))-d;
    q(8)- l3*sin(q(9))];
C0= q(3)-theta;         % 駆動拘束(theta1は運動学により与えられるthetaと同じ)

C=[C1;
   C2;
   C3;
   C4;
   C0];

% ヤコビアンマトリクス %
Cq1=[ 1  0  l1*sin(q(3)) 0 0              0  0  0             0;
      0  1 -l1*cos(q(3)) 0 0              0  0  0             0];
Cq2=[-1  0  l1*sin(q(3)) 1 0  2*d*sin(q(6))  0  0             0;
      0 -1 -l1*cos(q(3)) 0 1 -2*d*cos(q(6))  0  0             0];
Cq3=[ 0  0            0  1 0    d*sin(q(6)) -1  0  l3*sin(q(9));
      0  0            0  0 1   -d*cos(q(6))  0 -1 -l3*cos(q(9))];
Cq4=[ 0  0            0  0 0              0  1  0  l3*sin(q(9));
      0  0            0  0 0              0  0  1 -l3*cos(q(9))];
Cq0=[ 0  0            1  0 0              0  0  0             0];	%駆動拘束

Cq=[Cq1;
    Cq2;
    Cq3;
    Cq4;
    Cq0];

%     disp([t det(Cq)]);
%     if abs(det(Cq))<1e-6 
%         pause;
%     end
    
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

Ct(9)=-dtheta;

eta=-Ct;

v=transpose(Cq\eta);

%***********************************************
% 加速度
% 加速度方程式から解く

Cqdq1=[ v(1)+l1*v(3)*sin(q(3));
        v(2)-l1*v(3)*cos(q(3))];
Cqdq2=[-v(1)+l1*v(3)*sin(q(3))+v(4)+2*d*v(6)*sin(q(6));
       -v(2)-l1*v(3)*cos(q(3))+v(5)-2*d*v(6)*cos(q(6))];
Cqdq3=[ v(4)+ d*v(6)*sin(q(6))-v(7)+ l3*v(9)*sin(q(9));
        v(5)- d*v(6)*cos(q(6))-v(8)- l3*v(9)*cos(q(9))];
Cqdq4=[                        v(7)+ l3*v(9)*sin(q(9));
                               v(8)- l3*v(9)*cos(q(9))];
Cqdq0=[v(9)];
Cqdq=[Cqdq1;
      Cqdq2;
      Cqdq3;
      Cqdq4;
      Cqdq0];%駆動拘束


Cqdqq1=[0 0 l1*v(3)*cos(q(3)) 0 0                  0 0 0                  0;
        0 0 l1*v(3)*sin(q(3)) 0 0                  0 0 0                  0];
Cqdqq2=[0 0 l1*v(3)*cos(q(3)) 0 0 2*d*v(6)*cos(q(6)) 0 0                  0;
        0 0 l1*v(3)*sin(q(3)) 0 0 2*d*v(6)*sin(q(6)) 0 0                  0];
Cqdqq3=[0 0                 0 0 0   d*v(6)*cos(q(6)) 0 0  l3*v(9)*cos(q(9));
        0 0                 0 0 0   d*v(6)*sin(q(6)) 0 0  l3*v(9)*sin(q(9))];
Cqdqq4=[0 0                 0 0 0                  0 0 0  l3*v(9)*cos(q(9));
        0 0                 0 0 0                  0 0 0  l3*v(9)*sin(q(9))];
Cqdqq0=[0 0                 0 0 0                  0 0 0                  0];
Cqdqq=[Cqdqq1;
       Cqdqq2;
       Cqdqq3;
       Cqdqq4;
       Cqdqq0];%駆動拘束

Cqt=zeros(n,n);

Ctt=zeros(n,1);
Ctt(n)=-ddtheta;

% 加速度方程式 %

gamma=-(Cqdqq*v'+2*Cqt*v'+Ctt);

a=transpose(Cq\gamma);
