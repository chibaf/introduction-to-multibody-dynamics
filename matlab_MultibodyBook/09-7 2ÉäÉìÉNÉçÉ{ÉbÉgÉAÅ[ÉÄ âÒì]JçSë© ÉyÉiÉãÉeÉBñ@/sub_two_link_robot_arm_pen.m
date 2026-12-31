% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

 
 
function dy=sub_two_link_robot_arm_pen(t,y)
global l1 l2 Mr m1 m2 g km cm om B theta10 theta1amp kC cC err_i_1 err_i_2 im


% 配位ベクトル %
q=[y(1);y(2);y(3);y(4);y(5);y(6)];

% 速度ベクトル %
v=[y(7);y(8);y(9);y(10);y(11);y(12)];

%********************************
% 運動指令
theta_r1 = theta10 +  theta1amp*sin(om*t);
theta_r2 = asin( (B-2*l1*sin(theta_r1)) / (2*l2) );

dtheta_r1 = theta1amp*om*cos(om*t);
dtheta_r2 = -(theta1amp*l1*om*cos(om*t)*cos(pi/6 + theta1amp*sin(om*t)))/(l2*(1 - (B - 2*l1*sin(pi/6 + theta1amp*sin(om*t)))^2/(4*l2^2))^(1/2));

%********************************
err_i_1 = (q(3)-theta_r1)*0.04 + err_i_1;
err_i_2 = (q(6)-theta_r2)*0.04 + err_i_2;

n1m = -km*(q(3)-theta_r1) - cm*(v(3)-dtheta_r1) - im*err_i_1;
n2m = -km*(q(6)-theta_r2) - cm*(v(6)-dtheta_r2) - im*err_i_2;

% 外力マトリクス %
Q=[0 -m1*g n1m-n2m 0 -m2*g n2m]';
%********************************
% 拘束1 %
C1x=q(1)-l1*cos(q(3));
C1y=q(2)-l1*sin(q(3));

dC1x=v(1)+l1*v(3)*sin(q(3));
dC1y=v(2)-l1*v(3)*cos(q(3));

fC10x=-kC*C1x;
fC10y=-kC*C1y;

fC10x=-kC*C1x-cC*dC1x;
fC10y=-kC*C1y-cC*dC1y;

xC10=-l1*cos(q(3));
yC10=-l1*sin(q(3));

nC1=xC10*fC10y-yC10*fC10x;

fC1=[fC10x;fC10y;nC1*11;0;0;0];

%********************************
% 拘束2 %
C2x=(q(1)+l1*cos(q(3)))-(q(4)-l2*cos(q(6)));
C2y=(q(2)+l1*sin(q(3)))-(q(5)-l2*sin(q(6)));

dC2x=(v(1)-l1*v(3)*sin(q(3)))-(v(4)+l1*v(6)*sin(q(6)));
dC2y=(v(2)+l1*v(3)*cos(q(3)))-(v(5)-l1*v(6)*cos(q(6)));

fC12x=-kC*C2x-cC*dC2x;
fC12y=-kC*C2y-cC*dC2x;

xC12= l1*cos(q(3));
yC12= l1*sin(q(3));

nC12=xC12*fC12y-yC12*fC12x;

fC21x=-fC12x;
fC21y=-fC12y;

xC21=-l2*cos(q(6));
yC21=-l2*sin(q(6));

nC21=xC21*fC21y-yC21*fC21x;

fC2=[fC12x;fC12y;nC12*11;fC21x;fC21y;nC21*11];

%********************************

dq=v;
dv=Mr*(Q+fC1+fC2);

dy=[dq;dv];
