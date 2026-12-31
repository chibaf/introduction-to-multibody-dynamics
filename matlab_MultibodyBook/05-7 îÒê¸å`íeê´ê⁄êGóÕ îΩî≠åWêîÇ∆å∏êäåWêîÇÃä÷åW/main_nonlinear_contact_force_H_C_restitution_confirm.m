% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global K cr Mr Q v0

%---------------------------------
% ３：定数の定義
% definition of constant values

% body parameters
% 物体に関するパラメータ

m=1;

Mr=1/m;

% external force vector
% 外力マトリックス

Q=0;

% 弾性力モデルのパラメータ
% parameters of contact force model

kc=1.0e6;		% spring coefficient

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

dx0	=10;
px0	=-dx0/2.0;

y0=[px0;dx0];

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;		 % Integration start time
tf=1;		 % Integration end time
step=0.0001; % Integration step
ndat=(1/step)*tf;


n_cr=100;

for i_cr=1:n_cr
	clear y;

	cr=1.0-0.3*(i_cr/n_cr);		% coefficient of restitution

	v0=dx0;
	K=kc;

	%---------------------------------
	% ６-１：数値シミュレーションの実行
	% numerical integration

	% ode45の説明
	% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
	% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される


	[t,y]=ode45(@sub_nonlinear_contact_force_H_C,[t0:step:tf],y0);

	cr_check(i_cr,1)=cr;
	cr_check(i_cr,2)=-y(end,2)/y(1,2);

	figure(2)
		plot(cr_check(:,1),cr_check(:,2),'ro-')
		hold on
	
end


%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(2)
	plot(cr_check(:,1),cr_check(:,1),'b--')

	xlabel('coefficient of restitution c_{res}')
	ylabel('estimated c_{res} (Hunt and Crossley)')
    grid on
    ylim([0.7 1.0])
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %
    fname=strcat('cr vs cr_estimation Hunt and Crossley.fig');
    saveas(gcf,fname,'fig');

%---------------------------------

