% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function [dy,Fcont]=sub_linear_contact_force_K_V(t,y)

global kc cc Mr Q

% 配位ベクトル %
q=y(1);

% 速度ベクトル %
v=y(2);

Fcont=0;

if y(1)>0.0
    Fcont=-kc*q-cc*v;
end

dq=v;
dv=Mr*(Q+Fcont);     %Q=0ならdv = Mr*Fcont

dy=[dq;dv];
