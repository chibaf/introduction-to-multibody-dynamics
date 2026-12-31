% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

function dy=sub_particle_spring_damper(t,y)

%---------------------------------
% １：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global k c Mr Fg

%---------------------------------
% ２：１階の微分方程式として運動方程式を記述


% 配位ベクトル

q=[y(1);y(2)];

% 速度ベクトル

v=[y(3);y(4)];

% 一般化外力ベクトル

Fkc=[-c*v(1)-k*q(1);
     -c*v(2)-k*q(2)];
Q=Fkc+Fg;

% １階の微分方程式表記

dq=v;
dv=Mr*Q;

% １階の微分方程式全体を組み合わせ

dy=[dq;dv];  %ydot = [v 0]' + [0 MrQ]' = [dq dv]'
