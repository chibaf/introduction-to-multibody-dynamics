% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

function dy=sub_particle(t,y)

%---------------------------------
% １：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global Mr Q

%---------------------------------
% ２：１階の微分方程式として運動方程式を記述

% 配位ベクトル(x,y)

q=[y(1);y(2)];

% 速度ベクトル(dx/dt,dy/dt)

v=[y(3);y(4)];

% １階の微分方程式表記

dq=v;		% dq/dt=v
dv=Mr*Q;	% dv/dt=inv(M)*Q

% １階の微分方程式全体を組み合わせ

dy=[dq;dv];	%ydot = [v 0]' + [0 MrQ]' = [dq dv]'
