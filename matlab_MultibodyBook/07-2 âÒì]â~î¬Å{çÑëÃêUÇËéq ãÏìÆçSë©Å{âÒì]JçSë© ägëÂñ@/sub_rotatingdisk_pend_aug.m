% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.



function [xdot,Qc]=sub_rotatingdisk_pend_aug(t,x)
global l Mr m c g R10 om

% 速度ベクトル %
dq=[x(4);x(5);x(6)];

% 外力マトリクス %
Q=[0 -m*g -c*(x(6)-om)]';

% 拘束式 %

xC=R10*cos(om*t);	% メイン円板のCPVA取り付け点
yC=R10*sin(om*t);

dxC=-om*R10*sin(om*t);
dyC= om*R10*cos(om*t);

ddxC=-om^2*R10*cos(om*t);
ddyC=-om^2*R10*sin(om*t);

C=[x(1)-l*cos(x(3))-xC;
   x(2)-l*sin(x(3))-yC];

% ヤコビアンマトリクス %
Cq=[1 0  l*sin(x(3));
    0 1 -l*cos(x(3))];

Cqt=[0 0 0;
     0 0 0];

 Ct=[-dxC;
     -dyC];

Cqdq=[dq(1)+dq(3)*l*sin(x(3));
      dq(2)-dq(3)*l*cos(x(3))];

Cqdqq=[0 0 dq(3)*l*cos(x(3));
       0 0 dq(3)*l*sin(x(3))];

Cqdqqdq=[dq(3)^2*l*cos(x(3));
         dq(3)^2*l*sin(x(3))];

Ctt=[-ddxC;
     -ddyC];

% 加速度方程式 %
gamma=-(Cqdqq*dq+2*Cqt*dq+Ctt);

% バウムガルテの安定化法 %
alf=10;
beta=10;
bgamma=gamma-2*alf*(Cq*dq+Ct)-beta^2*C;

Qc=-Cq'*inv(Cq*Mr*Cq')*(Cq*Mr*Q-bgamma);
ddq=Mr*(Q+Qc);

xdot=[dq;ddq];
