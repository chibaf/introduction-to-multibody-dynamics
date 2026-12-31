% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

function dy=sub_bouncing_sliding_rolling_disk(t,y)

global kc cc Mr Q mu r cr ctheta

% 配位ベクトル %
 q=[y(1);y(2);y(3)];
% 速度ベクトル %
 v=[y(4);y(5);y(6)];

% velocity at contact point(lower bottom of disk)
% 接触点における速度（円板最下点の速度）
vc=v(1)+r*v(3);

Fn=0;

if q(2)< r
	Fn = -kc*(q(2)-r)-cc*v(2);
end

Ft=-mu*Fn*sign(vc);
n=Ft*r;

Fcont=[-cr*v(1)+Ft;-cr*v(2)+Fn;-ctheta*v(3)+n];

dq=v;
dv=Mr*(Q+Fcont);

dy=[dq;dv];
