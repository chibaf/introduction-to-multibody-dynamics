% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global  Jr 

%---------------------------------
% ３：定数の定義
% definition of constant values

% 物体に関するパラメータ
% body parameters

l=1;        % m
g=9.81;     %m/s^2
J=10;		% kgm^2
Jr = 1/J ;

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

theta(1) = pi/6;
dtheta(1) = 0;

y0=[theta(1) dtheta(1)];

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;		% Integration start time
tf=10;		% Integration end time
step=0.05;	% Integration step
ndat=(1/step)*tf;


%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,y]=ode45(@sub_rotation_motion,[t0:step:tf],y0);

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)
	subplot(2,1,1)
	plot(t,y(:,1),'r-')
	xlabel('time (s)')
	ylabel('\theta (rad)')
	grid on
    ylim([0 12])
    yticks([0:4:12])

	subplot(2,1,2)
	plot(t,y(:,2),'r-')
	%legend('dphi/dt')
	xlabel('time (s)')
	ylabel('\omega (rad/s)')
	grid on
    yticks([0:0.5:2])

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %
    fname=strcat('time_history.fig');    %図の名前の定義
    saveas(gcf,fname,'fig');            %gcf(現在表示された図)をファイル名fnameでfig形式で保存

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(2)

    writerObj = VideoWriter('rotating_bar.mp4', 'MPEG-4'); 
    open(writerObj);    % for maing movie

for i=1:n
	rx = l*cos(y(i,1));
	ry = l*sin(y(i,1));
	plot( [rx,-rx], [ry,-ry], 'linewidth', 4); 
    hold on
    plot( 0,0, 'ko','MarkerSize', 10); 
    hold off

	axis([-2,2,-2,2],'square');    % Set the coordinate axis
	grid on; drawnow();

	frame = getframe;           % for making movie
	writeVideo(writerObj,frame);% for making movie
    
end

    close(writerObj);% for making movie

%--------------------------------------------------------- 
% ９：解析結果のコマ送り描画


figure(3) 
hold on;

for i=1:20:n      %コマ送り
		rx = l*cos(y(i,1));
	    ry = l*sin(y(i,1));

	    plot( [rx,-rx], [ry,-ry], 'linewidth', 4); 
		% plot([始点x,終点x],[始点y,終点y])
        plot( 0,0, 'ko','MarkerSize', 10); 

        axis([-2,2,-2,2],'square');    %座標軸の設定

		grid on; 
end

	xlabel('x(m)')
	ylabel('y(m)')
	
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %
    fname=strcat('planar rotating bar.fig');
    saveas(gcf,fname,'fig');
    fname=strcat('planar rotating bar.jpg');
    saveas(gcf,fname,'jpg');

%---------------------------------
