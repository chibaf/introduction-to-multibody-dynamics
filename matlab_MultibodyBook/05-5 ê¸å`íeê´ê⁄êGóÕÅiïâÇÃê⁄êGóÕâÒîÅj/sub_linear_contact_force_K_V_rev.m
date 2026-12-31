% ソルバーで解く対象を記述したsubプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.



function [dy,Fcont]=sub_linear_contact_force_K_V_rev(t,y)

global kc cc Mr Q

% 配位ベクトル %
q=y(1);

% 速度ベクトル %
v=y(2);

Fcont=0;

if q>0.0             %delta>0のとき
    Ftmp=-kc*q-cc*v;
	if Ftmp<0        
		Fcont=Ftmp;
	else
		Fcont=0;
	end
end

dq=v;
dv=Mr*(Q+Fcont);

dy=[dq;dv];
