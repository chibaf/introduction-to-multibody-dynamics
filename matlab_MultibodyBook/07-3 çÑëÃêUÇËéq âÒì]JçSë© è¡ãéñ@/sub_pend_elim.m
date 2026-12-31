% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

function x_Idot=sub_pend_emb(t,x_I)
global nb l M_ID Q_ID

% 拘束式のヤコビ行列C_IDqを用いてBを求める
% そのために拘束式C_IDを構築する必要がある
% したがって，独立変数qIから従属変数qB，およびその時間導関数dqI,dqBを求めないといけない

q(3,1)=x_I(1);		% φ
q(1,1)=l*cos(q(3));	% x
q(2,1)=l*sin(q(3));	% y

v(3,1)=x_I(2);			% dφ/dt
v(1,1)=-l*sin(q(3))*v(3);	% dx/dt
v(2,1)= l*cos(q(3))*v(3);	% dy/dt


% velocity vector 速度ベクトル %

q_ID=[q(3);q(1);q(2)];	% q_I,q_Dの順にする
v_ID=[v(3);v(1);v(2)];	% v_I,v_Dの順にする

%*******************************
%*******************************
%	拘束式と加速度方程式

% Constraint 拘束式（これは従来のままでよい）
C=[q(1)-l*cos(q(3));
   q(2)-l*sin(q(3))];

% Jacobian matrix ヤコビマトリクス %

Cq= [1 0  l*sin(q(3));		
     0 1 -l*cos(q(3))];	    % 従来の拡大法のまま

Ct=[0;
    0];						% 従来の拡大法のまま

Cqdq=[v(1)+l*v(3)*sin(q(3));
      v(2)-l*v(3)*cos(q(3))];% 従来の拡大法のまま

Cqdqq=[0 0 l*v(3)*cos(q(3));
       0 0 l*v(3)*sin(q(3))];% 従来の拡大法のまま

Cqdqqdq=[v(3)^2*l*cos(q(3));
         v(3)^2*l*sin(q(3))];% 従来の拡大法のまま

Cqt=[0 0 0;
     0 0 0];% 従来の拡大法のまま

Ctt=[0;
     0];% 従来の拡大法のまま

% Acceleration equation 加速度方程式 %
gamma=-(Cqdqq*v+2*Cqt*v+Ctt);% 従来の拡大法のまま

%*******************************
%*******************************
% 消去法

CqI=Cq(:,3);
CqD=Cq(:,1:2);

CqID= [CqI CqD];	% 並び替えたヤコビマトリクス


B=[	eye(1);
	-inv(CqD)*CqI];		% 速度変換行列

sigma=[ zeros(1);
	inv(CqD)*gamma];	%

M_I=B'*M_ID*B;
Q_I=B'*(Q_ID-M_ID*sigma);

dq_I =[x_I(2)];
dv_I=inv(M_I)*Q_I;

disp([x_I(1) B'*(Q_ID)]) % 参考値として記述する

x_Idot=[dq_I;dv_I];

%*******************************
%*******************************
