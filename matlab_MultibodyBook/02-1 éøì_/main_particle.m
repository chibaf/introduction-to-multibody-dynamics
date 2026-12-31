% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global Mr Q

%---------------------------------
% ３：定数の定義
% definition of constant values

% 重力加速度
% gravitational constant

g=9.81;     % m/s^2

% 物体に関するパラメータ
% body parameters

% 質量マトリックス
% mass matrix 

m=2;			% kg
M=diag([m m]);  %[m 0;0 m]と同じ
Mr=inv(M);      %Mの逆行列

% 重力ベクトル
% gravitational force vector

Q=[0 -m*g]';

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

px(1) =0.0;
py(1) =1;
dx(1)=3;
dy(1)=1;

y0=[px(1) py(1) dx(1) dy(1)];  %状態変数ベクトルの初期値

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;		% 開始時刻 Integration start time
tf=1;		% 終了時刻 Integration end time
step=0.02;	% 時間増分 Integration step
ndat=(1/step)*tf; % 時刻歴データ数 data number

%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,y]=ode45(@sub_particle,[t0:step:tf],y0);

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1) % 図1フレームを描画
	subplot(4,1,1)         %4行1列の構成で図を描く．そのうちの1枚目を指定
	plot(t,y(:,1),'r-')    %状態変数yの第1列要素,すなわち変位xをtに対してプロット
	%legend('x')            %凡例
	xlabel('time (s)','FontSize', 14)	% 図のx軸のラベル指定
	ylabel('x (m)','FontSize', 14)		% 図のy軸のラベル指定
	grid on					%格子線あり

	subplot(4,1,2)			%4行1列の構成の図のうちの2枚目を指定
	plot(t,y(:,2),'r-')		%状態変数yの第2列要素,すなわち変位yをtに対してプロット
	%legend('y')				%凡例
	xlabel('time (s)')	% 図のx軸のラベル指定
	ylabel('y (m)')			% 図のy軸のラベル指定
	grid on					%格子線あり

	subplot(4,1,3)			%4行1列の構成の図のうちの3枚目を指定
	plot(t,y(:,3),'r-')		%状態変数yの第2列要素,すなわち速度dx/dtをtに対してプロット
	%legend('dx/dt')			%凡例
	xlabel('time (s)')	% 図のx軸のラベル指定
	ylabel('dx/dt (m/s)')		% 図のy軸のラベル指定
	grid on					%格子線あり

	subplot(4,1,4)			%4行1列の構成の図のうちの4枚目を指定
	plot(t,y(:,4),'r-')		%状態変数yの第2列要素,すなわち速度dx/dtをtに対してプロット
	%legend('dy/dt')			%凡例
	xlabel('time (s)')	% 図のx軸のラベル指定
	ylabel('dy/dt (m/s)')		% 図のy軸のラベル指定
	grid on					%格子線あり

	set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %フォントサイズ指定
	fname=strcat('time_history.fig');		%図の名前の定義
	saveas(gcf,fname,'fig');				%gcf(現在表示された図)をファイル名fnameでfig形式で保存

% trajectory
% 軌道

figure(2)
	plot(y(:,1),y(:,2),'r-')        %x-y座標への物体軌道のプロット
	%legend('x-y')
	xlabel('x (m)')
	ylabel('y (m)')
	axis([0,3.5,-2,1.5],'square');  %軸範囲の設定
	grid on

	set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %フォントサイズ指定
	fname=strcat('particle_xy.fig');		%図の名前の定義
	saveas(gcf,fname,'fig');				%gcf(現在表示された図)をファイル名fnameでfig形式で保存

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(y(:,1));

figure(3)

    writerObj = VideoWriter('particle.mp4','MPEG-4'); 
    % Octaveでは 末尾の  ,'MPEG-4'  を取る

    open(writerObj);    % for making movie

for i=1:n
	% plot([始点x,終点x],[始点y,終点y])

	plot( y(i,1),y(i,2), 'ro'); 
	axis([0,3.5,-2,1.5],'square');    %座標軸の設定
	grid on; 
	drawnow();

	frame = getframe;           % for making movie
	writeVideo(writerObj,frame);% for making movie

end

    close(writerObj);% for making movie

%---------------------------------

