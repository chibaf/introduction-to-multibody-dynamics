% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function [dy,Fcont]=sub_hertzian_contact_force(t,y)

global K Mr Q

% 配位ベクトル %
q=y(1);

% 速度ベクトル %
v=y(2);

Fcont=0;

if q>0.0            
    Fcont=-K*abs(q)^1.5; %非線形指数ファクターn= 3/2= 1.5
end

dq=v;
dv=Mr*(Q+Fcont);

dy=[dq;dv];
