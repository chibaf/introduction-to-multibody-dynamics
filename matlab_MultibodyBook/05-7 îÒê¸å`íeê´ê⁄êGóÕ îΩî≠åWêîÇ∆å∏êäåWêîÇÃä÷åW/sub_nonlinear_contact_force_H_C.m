% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


function dy=sub_nonlinear_contact_force_H_C(t,y)
global K cr Mr Q v0

% 配位ベクトル %
q=y(1);

% 速度ベクトル %
v=y(2);

Fcont=0;

if q>0.0
	Xi=3*K*(1-cr)/(2*v0);
	D=Xi*q^1.5;
    Fcont=-(K*q^1.5+D*v);
end


dq=v;
dv=Mr*(Q+Fcont);

dy=[dq;dv];
