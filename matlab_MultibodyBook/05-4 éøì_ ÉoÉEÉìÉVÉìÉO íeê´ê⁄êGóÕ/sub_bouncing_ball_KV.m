% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function dy=sub_bouncing_ball(t,y)

global kc cc Mr Fg

% 配位ベクトル %
q=[y(1);y(2)];

% 速度ベクトル %
v=[y(3);y(4)];

Fcont= 0;

if y(2)<0.0
    Fcont=-kc*q(2)-cc*v(2);  %仮想接触力
end

Q=Fg + [0.0;Fcont];          %Q=[0 -mg+Fcont]'

dq=v;
dv=Mr*Q;

dy=[dq;dv];  %ydot = [v 0]' + [0 MrQ]' = [dq dv]'
