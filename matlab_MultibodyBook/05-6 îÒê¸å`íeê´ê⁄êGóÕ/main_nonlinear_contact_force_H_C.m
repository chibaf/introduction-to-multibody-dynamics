% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global K cres Mr Q ddelta


%---------------------------------
% ３：定数の定義
% definition of constant values

% body parameters
% 物体に関するパラメータ

m=1;

% 質量マトリックス
% mass matrix 

Mr=1/m;

% 外力マトリックス
% external force vector

Q=0;

% 弾性接触力パラメータ

K=2.4e4;
cres=0.8;

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

px0	=-0.1;
dx0	=0.2;

ddelta=dx0;          %接触開始時の速度

y0=[px0;dx0];

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;		 % Integration start time
tf=1;		 % Integration end time
step=0.0001; % Integration step
ndat=(1/step)*tf;


%---------------------------------
% ６ー１：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

% 非線形弾性接触力モデル


[t,y]=ode45(@sub_nonlinear_contact_force_H_C,[t0:step:tf],y0);

for i = 1:length(t)  % subプログラム内で計算した弾性力の呼び出し
    [~,Fcont(i,:)] = sub_nonlinear_contact_force_H_C(t(i),y(i,:));
end

%---------------------------------
% ７ー１：解析結果の時刻歴と軌道の描画
% time history

figure(1)
	subplot(3,1,1)
	plot(t,y(:,1),'r-')
	%legend('x')
	xlabel('time (s)')
	ylabel('x (m)')
	grid on

	subplot(3,1,2)
	plot(t,y(:,2),'r-')
	%legend('y')
	xlabel('time (s)')
	ylabel('y (m)')
	grid on

	subplot(3,1,3)
	plot(t,Fcont(:),'r-')
	%legend('contact force')
	xlabel('time (s)')
	ylabel('Contact force (N)')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('time_history.fig');
    saveas(gcf,fname,'fig');


figure(2)
	plot(y(:,1),-Fcont(:),'r-')
	
    xlabel('displacement \delta (m)')
	ylabel('Contact force -F_{contact} (N)')
    xlim([-0.01 0.01]);
    ylim([-1 10]);
    grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('contact_force vs x.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ６ー２：数値シミュレーションの実行
% numerical integration

% ヘルツの接触理論


[t,y2]=ode45(@sub_hertzian_contact_force,[t0:step:tf],y0);

for i = 1:length(t)  % subプログラム内で計算した弾性力の呼び出し
    [~,Fcont_Hertz(i,:)] = sub_hertzian_contact_force(t(i),y2(i,:));
end


%---------------------------------
% ７ー２：解析結果の時刻歴と軌道の描画
% time history

figure(3)
	plot(y(:,1),-Fcont(:),'r-')
    hold on
    plot(y2(:,1),-Fcont_Hertz(:),'b-')
    
    xlabel('displacement \delta (m)')
	ylabel('Contact force -F_{contact} (N)')
    xlim([-0.01 0.01]);
    ylim([-1 10]);
    grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('contact_force vs x2.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
