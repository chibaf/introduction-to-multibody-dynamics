% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

function dy = sub_rotation_motion_spring_damper(t,y)

%---------------------------------
% １：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global  Jr k_th c_th theta0

%---------------------------------
% ２：１階の微分方程式として運動方程式を記述

% 配位ベクトル

q	=y(1);

% 速度ベクトル

v	=y(2);

% 一般化外力ベクトル

n_ext = 1.0*sin(t);           %外モーメントnAに対応
n = -k_th*(q-theta0)-c_th*v+n_ext;

% １階の微分方程式表記

dq	=v;
dv	=Jr*n;

% １階の微分方程式全体を組み合わせ

dy = [dq;dv];
