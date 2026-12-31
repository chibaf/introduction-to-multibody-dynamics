% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function [dy,Fcont]=sub_nonlinear_contact_force_H_C(t,y)

global K cres Mr Q ddelta

% 配位ベクトル %
q=y(1);

% 速度ベクトル %
v=y(2);

Fcont=0;

if q>0.0
	Xi=3*K*(1-cres)/(2*ddelta);
	D=Xi*abs(q)^1.5;             %非線形指数ファクターn= 3/2= 1.5
    Fcont=-(K*abs(q)^1.5+D*v);
end

dq=v;
dv=Mr*(Q+Fcont);

dy=[dq;dv];
