% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function x_Idot=sub_vertical_pend_emb(t,x_I)
global nb nid ni nd g l M_ID Q_ID ya om m c c3 Q

% 拘束式のヤコビ行列Cqをを用いてBを求めるが，そのために拘束式を構築する必要がある
% したがって，独立変数から従属変数，およびその時間導関数を求めないといけない


q(1,1)=l*cos(x_I(1));	% x
q(2,1)=l*sin(x_I(1))+ya*cos(om*t);	% y
q(3,1)=x_I(1);		% φ

% velocity vector 速度ベクトル %

v(1,1)=-l*sin(x_I(1))*x_I(2);	% dx/dt
v(2,1)= l*cos(x_I(1))*x_I(2)-ya*om*sin(om*t);	% dy/dt
v(3,1)=x_I(2);		% dφ/dt

% velocity vector 速度ベクトル %

q_ID=[q(3);q(1);q(2)];	% q_I,q_Dの順にする
v_ID=[v(3);v(1);v(2)];	% v_I,v_Dの順にする


%*******************************
% 外力マトリクス %

Q	=[0 -m*g -c3*v(3)]'-c*[v(1);v(2);0]; %
Q_ID=[Q(3,1);Q(1:2,1)]; % q_I,q_D順に並べ替える	

%*******************************
%*******************************
%	拘束式と加速度方程式

% Constraint 拘束式（これは従来のままでよい）
C=[q(1)-l*cos(q(3));
   q(2)-l*sin(q(3))-ya*cos(om*t)];


% Jacobian matrix ヤコビアンマトリクス %
Cq= [1 0  l*sin(q(3));		
     0 1 -l*cos(q(3))];	    % 従来の拡大法のまま

Ct=[0;
    om*ya*sin(om*t)];

Cqdq=[v(1)+l*v(3)*sin(q(3));
      v(2)-l*v(3)*cos(q(3))];% 従来の拡大法のまま

Cqdqq=[0 0 l*v(3)*cos(q(3));
       0 0 l*v(3)*sin(q(3))];% 従来の拡大法のまま

Cqt=[0 0 0;
     0 0 0];

Ctt=[0;
     om^2*ya*cos(om*t)];

% Acceleration equation 加速度方程式 %
gamma=-(Cqdqq*v+2*Cqt*v+Ctt);

%*******************************
%*******************************
% 消去法

CqI=Cq(:,3);
CqD=Cq(:,1:2);

CqID= [CqI CqD];	% 並び替えたヤコビマトリクス

B=[	eye(ni);
	-inv(CqD)*CqI];		% 速度変換行列

sigma=[ zeros(ni,1);
	inv(CqD)*gamma];	%

M_I=B'*M_ID*B;
Q_I=B'*(Q_ID-M_ID*sigma);

dq_I =[x_I(ni+1:2*ni)];
dv_I=inv(M_I)*Q_I;

%disp([x_I(1) B'*(Q_ID)]) % 参考値として記述する

x_Idot=[dq_I;dv_I];

%*******************************
%*******************************
