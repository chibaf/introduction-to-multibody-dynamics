% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function dy=sub_sliding_rolling_disk_contactforce(t,y)

global mu r Mr Fn Q

% 配位ベクトル %
q=[y(1);y(2)];

% 速度ベクトル %
v=[y(3);y(4)];

vc=v(1)+r*v(2);  %接触点での速度

Ft=-mu*Fn*sign(vc);  %クーロン摩擦
n=Ft*r;

Fcont=[Ft;n];

dq=v;
dv=Mr*(Q+Fcont);

dy=[dq;dv];
