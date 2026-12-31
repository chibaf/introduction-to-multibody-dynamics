% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global k c Mr Fg

%---------------------------------
% ３：定数の定義
% definition of constant values

g=9.81;     % m/s^2

% body parameters
% 物体に関するパラメータ

m=5;        % kg
k=1e4;		% N/m
c=10;        % Ns/m

% mass matrix 
% 質量マトリックス

M=diag([m m]);   %[m 0;0 m]と同じ
Mr=inv(M);       %Mの逆行列

% gravitational force vector
% 重力ベクトル

Fg=[0 -m*g]';


%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

px(1) =0.01;
py(1) =0.01;
dx(1)=-0.2;
dy(1)= 0.2;

y0=[px(1) py(1) dx(1) dy(1)];  %状態変数ベクトルの初期値

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;		% Integration start time
tf=1;		% Integration end time
step=0.005;	% Integration step
ndat=(1/step)*tf;


%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,y]=ode45(@sub_particle_spring_damper,[t0:step:tf],y0);

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history


figure(1)
	subplot(4,1,1)         %4行1列の図の1枚目
	plot(t,y(:,1),'r-')    %状態変数yの第1列要素,すなわち変位xをtに対してプロット
	%legend('x')            %凡例
	xlabel('time (s)')
	ylabel('x (m)')
	grid on                %格子線あり

	subplot(4,1,2)         %4行1列の図の2枚目
	plot(t,y(:,2),'r-')    %状態変数yの第2列要素,すなわち変位yをtに対してプロット
	%legend('y')
	xlabel('time (s)')
	ylabel('y (m)')
	grid on

	subplot(4,1,3)
	plot(t,y(:,3),'r-')
	%legend('dx/dt')
	xlabel('time (s)')
	ylabel('dx (m/s)')
	grid on

	subplot(4,1,4)
	plot(t,y(:,4),'r-')
	%legend('dy/dt')
	xlabel('time (s)')
	ylabel('dy (m/s)')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %
    fname=strcat('time_history.fig');    %図の名前の定義
    saveas(gcf,fname,'fig');            %gcf(現在表示された図)をファイル名fnameでfig形式で保存

% trajectory
% 軌道

figure(2)
	plot(y(:,1),y(:,2),'r-')                      %x-y座標への物体軌道のプロット
	%legend('x-y')
	xlabel('x (m)')
	ylabel('y (m)')
	range=0.01;
	axis([-range,range,-range,range],'square');   %軸範囲の設定
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %
    fname=strcat('particle_spring_damper_xy.fig');                  %図の名前の定義
    saveas(gcf,fname,'fig');                          %gcf(現在表示された図)をファイル名fnameでfig形式で保存

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(y(:,1));

figure(3)

    writerObj = VideoWriter('particle_spring_damper.mp4','MPEG-4'); 
    % Octaveでは 末尾の  ,'MPEG-4'  を取る

    open(writerObj);    % ￥for making movie

for i=1:n

	% plot([始点x,終点x],[始点y,終点y])

	plot( y(i,1),y(i,2), 'ro','MarkerSize', 5); 
    hold on
    plot( [0,y(i,1)], [0,y(i,2)], '-b', 'linewidth', 2); %線分のプロット
    hold off
	range=0.01;
	axis([-range,range,-range,range],'square');    %座標軸の設定
	grid on; 
	drawnow();

	frame = getframe;           % for making movie
	writeVideo(writerObj,frame);% for making movie
    
end

    close(writerObj);% for making movie

%---------------------------------

