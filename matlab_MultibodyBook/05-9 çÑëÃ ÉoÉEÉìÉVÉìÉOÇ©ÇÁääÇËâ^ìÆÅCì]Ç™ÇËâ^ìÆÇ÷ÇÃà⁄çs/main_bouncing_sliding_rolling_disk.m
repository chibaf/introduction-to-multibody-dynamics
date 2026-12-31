% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global kc cc Mr Q mu r cr ctheta

%---------------------------------
% ３：定数の定義
% definition of constant values

g=9.81;     %m/s^2

% body parameters
% 物体に関するパラメータ

m=5;        
r=0.2;
Idisk=m*r^2/2.0;

% damping coefficient
% 減衰係数

cr=0.1;			% damping coefficient for translational motion
ctheta=0.001;	% damping coefficient for rotational motion

% parameters of contact force model and friction coefficient
% 弾性力モデルのパラメータと摩擦係数

kc=0.12e7;	%
cc=600;     %
mu=0.1; %

% mass matrix 
% 質量マトリックス

M=diag([m m Idisk]);
Mr=inv(M);

% external force vector
% 外力マトリックス

Q=[0 -m*g 0]';

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

px(1)	=0;
py(1)	=0.5;
theta(1)=0;
dx(1)	=30000/3600; % km/h => m/s
dy(1)	=0;
dtheta(1)	=0;

y0=[px(1) py(1) theta(1) dx(1) dy(1) dtheta(1)];

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;		% Integration start time
tf=10;		% Integration end time
step=0.01;	% Integration step
ndat=(1/step)*tf;


%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,x]=ode45(@sub_bouncing_sliding_rolling_disk,[t0:step:tf],y0);

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)
	subplot(6,1,1)
	plot(t,x(:,1),'r-')
	%xlabel('time (s)')
	ylabel('x (m)')
	grid on

	subplot(6,1,2)
	plot(t,x(:,2),'r-')
	%xlabel('time (s)')
	ylabel('y (m)')
	grid on

	subplot(6,1,3)
	plot(t,x(:,3),'r-')
	%xlabel('time (s)')
	ylabel('\theta (rad)')
	grid on

	subplot(6,1,4)
	plot(t,x(:,4),'r-')
	%xlabel('time (s)')
	ylabel('v_x (m/s)')
	grid on

	subplot(6,1,5)
	plot(t,x(:,6),'r-')
	%xlabel('time (s)')
	ylabel('\omega (rad/s)')
	grid on
	
	subplot(6,1,6)
	vc=x(:,4)/r+x(:,6);
	plot(t,vc(:),'r-')
	xlabel('time (s)')
	ylabel('v_A (m/s)')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 11) 
    fname=strcat('time_history.fig');
    saveas(gcf,fname,'fig');

% trajectory
% 軌跡

figure(2)
	plot(x(:,1),x(:,2),'r-')
	%legend('x-y')
	xlabel('x (m)')
	ylabel('y (m)')
	grid on
	range=30;
	axis([-1,range,-1,range],'square');

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('trajectory.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(3)

	writerObj = VideoWriter('drop_sliding_rolling_disk.mp4', 'MPEG-4');
	open(writerObj);

	hold on;

	for i=1:3:n*0.3  %
		
		cla
		viscircles([x(i,1) x(i,2)],r);

		x1s=x(i,1)+0.6*r*cos(x(i,3));
		y1s=x(i,2)+0.6*r*sin(x(i,3));

		x1e=x(i,1)+r*cos(x(i,3));
		y1e=x(i,2)+r*sin(x(i,3));

		b1x=[x1s x1e];
		b1y=[y1s y1e];

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 5); 
		title('Global coordinate system')

		axis([0,18,-5,5]); 
		grid on; drawnow();

        set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
		frame = getframe;
		writeVideo(writerObj,frame);  
	 
	end

	close(writerObj);

figure(4)

	writerObj = VideoWriter('sliding_rolling.mp4', 'MPEG-4'); 
	open(writerObj);

	subplot(1,2,1)	
	hold on;
	subplot(1,2,2)	
	hold on;

	txt = ['\mu =',num2str(mu)];
	sgtitle(txt)

	for i=1:n*0.2 	
		subplot(1,2,1)	
		cla
		viscircles([0 0],r);

		x1s=0.9*r*cos(x(i,3));
		y1s=0.9*r*sin(x(i,3));

		x1e=r*cos(x(i,3));
		y1e=r*sin(x(i,3));

		b1x=[x1s x1e];
		b1y=[y1s y1e];

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); 
		title('Global coordinate system')
		axis([-1.1*r,1.1*r,-1.1*r,1.1*r],'square');    

		grid on; box on; drawnow();

		subplot(1,2,2)		
		cla
		viscircles([0 0],r);

		rel_ang=x(i,1)/r+x(i,3);
		x1s=0.9*r*cos(rel_ang);
		y1s=0.9*r*sin(rel_ang);

		x1e=r*cos(rel_ang);
		y1e=r*sin(rel_ang);

		b1x=[x1s x1e];
		b1y=[y1s y1e];

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); 
		title('View from body fixed frame')
		axis([-1.1*r,1.1*r,-1.1*r,1.1*r],'square');   

		grid on; box on; drawnow();

        set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
		frame = getframe(figure(4));
		writeVideo(writerObj,frame);  
	 
	end

	close(writerObj);

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('sliding_rolling.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
