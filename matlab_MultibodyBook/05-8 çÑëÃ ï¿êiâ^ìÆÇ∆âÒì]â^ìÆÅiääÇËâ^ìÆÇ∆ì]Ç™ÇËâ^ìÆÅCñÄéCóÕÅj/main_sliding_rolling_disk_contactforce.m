% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global mu r Mr Fn Q

%---------------------------------
% ３：定数の定義
% definition of constant values

g=9.81;     %重力加速度

% body parameters
% 物体に関するパラメータ

m=5;        
r=0.1;
Idisk=m*r^2/2.0;  %円板の慣性モーメント

% Normal force and friction coefficient
% 垂直抗力と摩擦係数

Fn=m*g;
mu=0.3;

% mass matrix 
% 質量マトリックス

M=diag([m Idisk]);
Mr=inv(M);

% external force vector
% 外力マトリックス

Q=[0 0]';


%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

px(1)	=0;
dx(1)	=30e3/3600; % km/h => m/s
theta(1)=0;
dtheta(1)	=0;

y0=[px(1) theta(1) dx(1) dtheta(1)];

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;		% Integration start time
tf=5;		% Integration end time
step=0.005;	% Integration step
ndat=(1/step)*tf;


%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,x]=ode45(@sub_sliding_rolling_disk_contactforce,[t0:step:tf],y0);

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)
	subplot(5,1,1)
	plot(t,x(:,1),'r-')
	%xlabel('time (s)')
	ylabel('x (m)')
	grid on

	subplot(5,1,2)
	plot(t,x (:,2),'r-')
	%xlabel('time (s)')
	ylabel('\theta (rad)')
	grid on

	subplot(5,1,3)
	plot(t,x(:,3),'r-')
	%xlabel('time (s)')
	ylabel('v_G (m/s)')
	grid on

	subplot(5,1,4)
	plot(t,x(:,4),'r-')
	%xlabel('time (s)')
	ylabel('\omega (rad/s)')
	grid on

	subplot(5,1,5)
	vc=x(:,3)+r*x(:,4);     %接触点での速度
	plot(t,vc(:),'r-')
	xlabel('time (s)')
	ylabel('v_A (m/s)')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 12) 
    fname=strcat('time_history.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(2)
	writerObj = VideoWriter('sliding_rolling_disk_contactforce.mp4', 'MPEG-4'); % MP4書き出し
	open(writerObj);

	subplot(1,2,1)	%	全体座標系
	hold on;
	subplot(1,2,2)	%	回転座標系
	hold on;

	txt = ['\mu =',num2str(mu)];
	sgtitle(txt)

	for i=1:n*0.3  %簡易アニメーション
		
		subplot(1,2,1)	%	全体座標系
		cla
		viscircles([0 0],r);

		x1s=0.9*r*cos(x(i,2));    %回転位置を表す線分の端点1
		y1s=0.9*r*sin(x(i,2));

		x1e=r*cos(x(i,2));        %回転位置を表す線分の端点2
		y1e=r*sin(x(i,2));

		b1x=[x1s x1e];
		b1y=[y1s y1e];

		% plot([始点x,終点x],[始点y,終点y])
		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
		title('Global coordinate system')
		axis([-1.1*r,1.1*r,-1.1*r,1.1*r],'square');    %座標軸の設定

		grid on;
        box on;
        drawnow();

		subplot(1,2,2)	%	回転座標系
		cla
		viscircles([0 0],r);

		rel_ang=x(i,1)/r+x(i,2);
		x1s=0.9*r*cos(rel_ang);
		y1s=0.9*r*sin(rel_ang);

		x1e=r*cos(rel_ang);
		y1e=r*sin(rel_ang);

		b1x=[x1s x1e];
		b1y=[y1s y1e];

		% plot([始点x,終点x],[始点y,終点y])
		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
		title('View from body fixed frame')
		axis([-1.1*r,1.1*r,-1.1*r,1.1*r],'square');    %座標軸の設定

		grid on; 
        box on;
        drawnow();
        set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
		frame = getframe(figure(2));
		writeVideo(writerObj,frame);  
	 
	end

	close(writerObj);

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('sliding_rolling_disk_contactforce.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
