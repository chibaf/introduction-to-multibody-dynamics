% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global Mr fA nA

%---------------------------------
% ３：定数の定義
% definition of constant values

g = 9.81;

% body parameters
% 物体に関するパラメータ

m = 2;
l = 0.1;
J = m*l^2/12;

% mass matrix 
% 質量マトリックス

M=diag([m m J]);
Mr = inv(M);

% external force vector
% 外力マトリックス

fx 	= 0;
fy	= -m*g;       %鉛直方向の外力
fA = [fx fy]';
nA = 0.02;

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

px(1) = 0.1;
py(1) = 1;
theta(1) = 10*pi/180;     %初期角度
dx(1) = 2;
dy(1) = 6;
dtheta(1) = 0; 

y_0=[px(1) py(1) theta(1) dx(1) dy(1) dtheta(1)];


%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;		% Integration start time
tf=3;	    % Integration end time
step=0.05;	% Integration step
ndat = (1/step)*tf;


%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,y]=ode45(@sub_planar_rotating_bar,[t0:step:tf],y_0);

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)
	subplot(3,1,1)
	plot(t,y(:,1),'r-')
	% legend('x')
	% xlabel('time (s)')
	ylabel('x (m)')
	grid on

	subplot(3,1,2)
	plot(t,y(:,2),'r-')
	% legend('y')
	% xlabel('time (s)')
	ylabel('y (m)')
	grid on

	subplot(3,1,3)
	plot(t,y(:,3),'r-')
	% legend('\theta')
	xlabel('time (s)')
	ylabel('\theta (rad)')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %
    fname=strcat('time_history.fig');
    saveas(gcf,fname,'fig');


figure(2)
	subplot(6,1,1)
	plot(t,y(:,1),'r-')
	% legend('x')
	% xlabel('time (s)')
	ylabel('x (m)')
	grid on

	subplot(6,1,2)
	plot(t,y(:,2),'r-')
	% legend('y')
	% xlabel('time (s)')
	ylabel('y (m)')
	grid on

	subplot(6,1,3)
	plot(t,y(:,3),'r-')
	% legend('\theta')
	% xlabel('time (s)')
	ylabel('\theta (rad)')
	grid on

	subplot(6,1,4)
	plot(t,y(:,4),'r-')
	% legend('Vx')
	% xlabel('time (s)')
	ylabel('Vx (m/s)')
	grid on

	subplot(6,1,5)
	plot(t,y(:,5),'r-')
	% legend('Vy')
	% xlabel('time (s)')
	ylabel('Vy (m/s)')
	grid on

	subplot(6,1,6)
	plot(t,y(:,6),'r-')
	% legend('\omega')
	xlabel('time (s)')
	ylabel('\omega (rad/s)')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %
    fname=strcat('time_history2.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n = length(t);

figure(3)

	writerObj = VideoWriter('planer_rotating_bar.mp4', 'MPEG-4'); % MP4書き出し
	open(writerObj);

	for i=1:n      
		point1 = [l*cos(y(i,3)) l*sin(y(i,3))] + [y(i,1) y(i,2)];
		point2 = [-l*cos(y(i,3)) -l*sin(y(i,3))] + [y(i,1) y(i,2)];

		% plot([始点x,終点x],[始点y,終点y])

		plot( [point1(1),point2(1)], [point1(2),point2(2)], 'linewidth', 4); %線分のプロット
		axis([0,3,0,3],'square');    %座標軸の設定
		%axis equal;
		grid on; drawnow();
		%if ( i==0.1 ) sleep(1);   %初回は1秒待機
		%else sleep(0.01); endif  %この数値でアニメーション速度を調整

		frame = getframe(figure(3));
		writeVideo(writerObj,frame);  
	 
	end
	xlabel('x(m)')
	ylabel('y(m)')

	close(writerObj);

%--------------------------------------------------------- 
% ９：解析結果のコマ送り描画

figure(4)

	for i=1:2:n  %コマ送り    
		point1 = [l*cos(y(i,3)) l*sin(y(i,3))] + [y(i,1) y(i,2)];
		point2 = [-l*cos(y(i,3)) -l*sin(y(i,3))] + [y(i,1) y(i,2)];

		% plot([始点x,終点x],[始点y,終点y])

		plot( [point1(1),point2(1)], [point1(2),point2(2)], 'linewidth', 4); %線分のプロット
        hold on;
		axis([0,3,0,3],'square');    %座標軸の設定

		grid on; 
	 
    end

	xlabel('x(m)')
	ylabel('y(m)')


    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %
    fname=strcat('planar rotating bar xy.fig');
    saveas(gcf,fname,'fig');
    fname=strcat('planar rotating bar xy.jpg');
    saveas(gcf,fname,'jpg');

%---------------------------------
