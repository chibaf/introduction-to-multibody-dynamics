% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

function dy=sub_planar_rotating_bar_k_c(t,y)

global  Mr k c k_th c_th theta0 n_extamp f_ext fg

% 配位ベクトル %
 q=[y(1);y(2);y(3)];
% 速度ベクトル %
 v=[y(4);y(5);y(6)];

Qkc=[-k*q(1)-c*v(1);
     -k*q(2)-c*v(2);
     -k_th*(q(3)-theta0)-c_th*v(3)];      %Qkc = Qk + Qc, 並進ばね平衡点は原点より-k(xG-x0)=-kxG=-kq1 

n_ext = n_extamp*sin(t);

Q_ext = [f_ext;n_ext];

Q = Qkc + [fg;0] + Q_ext;     %Q = Qk + Qc + Qg + Q_ext, Qg=[Fg;0]

dq = v;
dv = Mr*Q;

dy=[dq;dv];
