% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function x_Idot=sub_rotatingdisk_pend_emb(t,x_I)
global nb nid ni nd l M_ID Q_ID m c g R10 om

% 拘束式のヤコビ行列Cqをを用いてBを求めるが，そのために拘束式を構築する必要がある
% したがって，独立変数から従属変数，およびその時間導関数を求めないといけない

q(3,1)=x_I(1);		% φ

xC=R10*cos(om*t);	% メイン円板のCPVA取り付け点
yC=R10*sin(om*t);
q(1,1)=xC+l*cos(q(3,1)); % x
q(2,1)=yC+l*sin(q(3,1)); % y

% velocity vector 速度ベクトル %

v(3,1)=x_I(2);		% dφ/dt
dxC=-R10*om*sin(om*t);
dyC= R10*om*cos(om*t);
v(1,1)=dxC-l*sin(q(3))*v(3);	% dx/dt
v(2,1)=dyC+l*cos(q(3))*v(3);	% dy/dt

% velocity vector 速度ベクトル %

q_ID=[q(3);q(1);q(2)];	% q_I,q_Dの順にする
v_ID=[v(3);v(1);v(2)];	% v_I,v_Dの順にする

ddxC=-R10*om^2*cos(om*t);
ddyC=-R10*om^2*sin(om*t);

%*******************************
% 外力マトリクス %
Q	=[0 -m*g -c*(v(3)-om)]'; %
Q_ID=[-c*(v(3)-om) 0 -m*g]'; % q_I,q_D順に並べ替える	

%*******************************
%*******************************
%	拘束式と加速度方程式

% Constraint 拘束式（これは従来のままでよい）
C=[q(1)-l*cos(q(3))-xC;
   q(2)-l*sin(q(3))-yC];


% Jacobian matrix ヤコビアンマトリクス %
Cq= [1 0  l*sin(q(3));		
     0 1 -l*cos(q(3))];	    % 従来の拡大法のまま

Ct=[ -dxC;
     -dyC];

Cqdq=[v(1)+l*v(3)*sin(q(3));
      v(2)-l*v(3)*cos(q(3))];% 従来の拡大法のまま

Cqdqq=[0 0 l*v(3)*cos(q(3));
       0 0 l*v(3)*sin(q(3))];% 従来の拡大法のまま

Cqt=[0 0 0;
     0 0 0];

Ctt=[-ddxC;
     -ddyC];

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

disp([x_I(1) B'*(Q_ID)]) % 参考値として記述する

x_Idot=[dq_I;dv_I];

%*******************************
%*******************************
