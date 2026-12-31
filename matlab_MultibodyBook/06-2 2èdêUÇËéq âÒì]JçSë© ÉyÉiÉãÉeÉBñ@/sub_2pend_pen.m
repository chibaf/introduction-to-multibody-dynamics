% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

function dy=subprogram3(t,y)

global l1 l2 Mr m1 m2 g krs1 krs2 crs1 crs2 kC theta10

% 配位ベクトル %
q=[y(1);y(2);y(3);y(4);y(5);y(6)];

% 速度ベクトル %
v=[y(7);y(8);y(9);y(10);y(11);y(12)];
 
% 外力マトリクス %
Q=[0 -m1*g -krs1*(q(3)-theta10)-crs1*v(3)-krs2*(q(3)-q(6))-crs2*(v(3)-v(6)) 0 -m2*g -krs2*(q(6)-q(3))-crs2*(v(6)-v(3))]';
 
%********************************
% 拘束1 %
C1x=q(1)-l1*cos(q(3));
C1y=q(2)-l1*sin(q(3));

fC10x=-kC*C1x;  %ペナルティ法の，地面-body1間の長さ0の仮想ばねによる力
fC10y=-kC*C1y;

xC10=-l1*cos(q(3));
yC10=-l1*sin(q(3));

nC1=xC10*fC10y-yC10*fC10x; %ペナルティ法の，地面-body1間の長さ0の仮想ばねによるトルク

fC1=[fC10x;fC10y;nC1;0;0;0];

%********************************
% 拘束2 %
C2x=(q(1)+l1*cos(q(3)))-(q(4)-l2*cos(q(6)));
C2y=(q(2)+l1*sin(q(3)))-(q(5)-l2*sin(q(6)));

fC12x=-kC*C2x;  %ペナルティ法の，body1-body2間の長さ0の仮想ばねによる力
fC12y=-kC*C2y;

xC12= l1*cos(q(3));
yC12= l1*sin(q(3));

nC12=xC12*fC12y-yC12*fC12x;  %ペナルティ法の，body1-body2間の長さ0の仮想ばねによるトルク

fC21x=-fC12x;
fC21y=-fC12y;

xC21=-l2*cos(q(6));
yC21=-l2*sin(q(6));

nC21=xC21*fC21y-yC21*fC21x;

fC2=[fC12x;fC12y;nC12;fC21x;fC21y;nC21];

%********************************

dq =v;
dv=Mr*(Q+fC1+fC2);
 
dy=[dq;dv];
