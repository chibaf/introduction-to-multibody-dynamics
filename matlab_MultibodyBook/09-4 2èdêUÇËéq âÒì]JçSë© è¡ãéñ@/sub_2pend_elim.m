% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function x_Idot=sub_2pend_emb(t,x_I)
global nb nid ni nd l1 l2 M_ID Q_ID

% 拘束式のヤコビ行列Cqを用いてBを求めるが，そのために拘束式を構築する必要がある
% したがって，独立変数から従属変数，およびその時間導関数を求めないといけない

q(3,1)=x_I(1);		% theta1
q(6,1)=x_I(2);		% theta2
q(1,1)=l1*cos(q(3));	% x1
q(2,1)=l1*sin(q(3));	% y1
q(4,1)=q(1)+l1*cos(q(3))+l2*cos(q(6));% x2
q(5,1)=q(2)+l1*sin(q(3))+l2*sin(q(6));% y2

% velocity vector 速度ベクトル %

v(3,1)=x_I(3);		% dtheta1/dt
v(6,1)=x_I(4);		% dtheta2/dt
v(1,1)=-l1*sin(q(3))*v(3);	% dx1/dt
v(2,1)= l1*cos(q(3))*v(3);	% dy1/dt
v(4,1)=v(1)-l1*sin(q(3))*v(3)-l2*sin(q(6))*v(6);% dx2/dt
v(5,1)=v(2)+l1*cos(q(3))*v(3)+l2*cos(q(6))*v(6);% dy2/dt

%*******************************
%*******************************
%	拘束式と加速度方程式

% Constraint 拘束式
C=[q(1)-l1*cos(q(3));
   q(2)-l1*sin(q(3));
   q(4)-l2*cos(q(6))-q(1)-l1*cos(q(3));
   q(5)-l2*sin(q(6))-q(2)-l1*sin(q(3))];


% Jacobian matrix ヤコビアンマトリクス %
Cq=[1  0  l1*sin(q(3)) 0 0 0;
    0  1 -l1*cos(q(3)) 0 0 0;
   -1  0  l1*sin(q(3)) 1 0  l2*sin(q(6));
    0 -1 -l1*cos(q(3)) 0 1 -l2*cos(q(6))];


Ct=zeros(4,1);

Cqdq=[v(1)+l1*v(3)*sin(q(3));
      v(2)-l1*v(3)*cos(q(3));
     -v(1)+l1*v(3)*sin(q(3))+v(4)+l2*v(6)*sin(q(6));
     -v(2)-l1*v(3)*cos(q(3))+v(5)-l2*v(6)*cos(q(6))];

Cqt=zeros(4,6);

Ctt=zeros(4,1);

Cqdqq=[0  0  l1*v(3)*cos(q(3)) 0 0 0;
       0  0  l1*v(3)*sin(q(3)) 0 0 0;
       0  0  l1*v(3)*cos(q(3)) 0 0 l2*v(6)*cos(q(6));
       0  0  l1*v(3)*sin(q(3)) 0 0 l2*v(6)*sin(q(6))];


% Acceleration equation 加速度方程式 %
gamma=-(Cqdqq*v+2*Cqt*v+Ctt);

%*******************************
%*******************************
% 消去法

CqI=[Cq(:,3) Cq(:,6)];
CqD=[Cq(:,1:2) Cq(:,4:5)];

CqID= [CqI CqD];	% 並び替えたヤコビマトリクス

B=[	eye(ni);
	-inv(CqD)*CqI];		% 速度変換行列

sigma=[ zeros(ni,1);
	inv(CqD)*gamma];	%

M_I=B'*M_ID*B;
Q_I=B'*(Q_ID-M_ID*sigma);

dq_I =[x_I(ni+1:2*ni)];
dv_I=inv(M_I)*Q_I;

disp([x_I(1:ni) B'*(Q_ID)]) % 参考値として記述する

x_Idot=[dq_I;dv_I];


%*******************************
%*******************************
