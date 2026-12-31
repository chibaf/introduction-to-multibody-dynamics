% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l Mr m c g R10 om kC

m=0.115;        %振子の質量
J=4.46e-6;      %慣性モーメント

c=1e-4;

l=7.6e-3;   %振子の長さ/2
g=9.81;     %重力加速度

R10=56.0e-3;
om_Hz=3.0;
om=om_Hz*2*pi;

kC=1e5; %ペナルティ法の剛性係数

% mass matrix 
% 質量マトリックス 

M=diag([m m J]);
Mr=inv(M);

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

xA0=R10*cos(0);	% メイン円板の振り子取り付け点
yA0=R10*sin(0);

theta(1)=-90*pi/180; % 振り子質量中心の初期位置
px(1)=xA0+l*cos(theta(1));
py(1)=yA0+l*sin(theta(1));


dtheta(1)=om;% 振り子質量中心の初速度
dx(1)=-(R10+l)*om*sin(0);
dy(1)= (R10+l)*om*cos(0);

y0=[px(1) py(1) theta(1) dx(1) dy(1) dtheta(1)];

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;       % Integration start time
tf=2;       % Integration end time
step=0.01;  % Integration step
ndat=(1/step)*tf;


%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,x]=ode45(@sub_rotatingdisk_pend_pen,[t0:step:tf],y0);

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)
    subplot(3,1,1)
    plot(t,x(:,1),'r-')
    %legend('x')
    %xlabel('time (s)')
    ylabel('x (m)')
    grid on
    ylim([-0.1 0.1])
    yticks(-0.1:0.05:0.1)

    subplot(3,1,2)
    plot(t,x(:,2),'r-')
    %legend('y')
    %xlabel('time (s)')
    ylabel('y (m)')
    grid on
    ylim([-0.1 0.1])
    yticks(-0.1:0.05:0.1)

    subplot(3,1,3)
    plot(t,x(:,3),'r-')
    %legend('\theta')
    xlabel('time (s)')
    ylabel('\theta (rad)')
    grid on
    ylim([0 40])
    yticks(0:10:40)

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('time_history.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(2)
    writerObj = VideoWriter('rotatingdisk_pendulum_pen.mp4', 'MPEG-4'); % MP4書き出し
    open(writerObj);

	subplot(1,2,1)	%	全体座標系
	hold on;
	subplot(1,2,2)	%	回転座標系
	hold on;

	txt = ['\omega =',num2str(om/2/pi),'Hz'];
	sgtitle(txt)

	for i=1:ndat  %簡易アニメーション
		
		subplot(1,2,1)	%	全体座標系
	    cla
	    viscircles([0 0],R10*1.1);

		x1s=x(i,1)-l*cos(x(i,3));
		y1s=x(i,2)-l*sin(x(i,3));
		x1e=x(i,1)+l*cos(x(i,3));
		y1e=x(i,2)+l*sin(x(i,3));

	    b1x=[x1s x1e];
	    b1y=[y1s y1e];

	    % plot([始点x,終点x],[始点y,終点y])
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    title('全体座標系')
	    axis([-0.1,0.1,-0.1,0.1],'square');    %座標軸の設定

	    grid on; drawnow();

		subplot(1,2,2)	%	回転座標系
	    cla
	    viscircles([0 0],R10*1.1);

		x1rs=x1s*cos(-om*t(i))-y1s*sin(-om*t(i));
		y1rs=x1s*sin(-om*t(i))+y1s*cos(-om*t(i));
		x1re=x1e*cos(-om*t(i))-y1e*sin(-om*t(i));
		y1re=x1e*sin(-om*t(i))+y1e*cos(-om*t(i));


	    b1x=[x1rs x1re];
	    b1y=[y1rs y1re];

	    % plot([始点x,終点x],[始点y,終点y])
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    title('回転座標系')
	    axis([-0.1,0.1,-0.1,0.1],'square');    %座標軸の設定

	    grid on; drawnow();
	    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 12) 
	    frame = getframe;
	    writeVideo(writerObj,frame);  
	 
	end

	subplot(1,2,1)	%	全体座標系
	xlabel('x (m)')
	ylabel('y (m)')
	subplot(1,2,2)	%	全体座標系
	xlabel('x (m)')
	ylabel('y (m)')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 12) 
    close(writerObj); 

%---------------------------------
% ９：解析結果のコマ送り描画

figure(3)

	subplot(1,2,1)	%	全体座標系
	hold on;
	subplot(1,2,2)	%	回転座標系
	hold on;

	txt = ['\omega =',num2str(om/2/pi),'Hz'];
	sgtitle(txt)

	for i=1:21:ndat  %コマ送り
		
		subplot(1,2,1)	%	全体座標系
	    viscircles([0 0],R10*1.1);

		x1s=x(i,1)-l*cos(x(i,3));
		y1s=x(i,2)-l*sin(x(i,3));
		x1e=x(i,1)+l*cos(x(i,3));
		y1e=x(i,2)+l*sin(x(i,3));

	    b1x=[x1s x1e];
	    b1y=[y1s y1e];

	    % plot([始点x,終点x],[始点y,終点y])
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    title('全体座標系')
	    axis([-0.1,0.1,-0.1,0.1],'square');    %座標軸の設定

	    grid on; 
	    box on;

		subplot(1,2,2)	%	回転座標系
	    viscircles([0 0],R10*1.1);

		x1rs=x1s*cos(-om*t(i))-y1s*sin(-om*t(i));
		y1rs=x1s*sin(-om*t(i))+y1s*cos(-om*t(i));
		x1re=x1e*cos(-om*t(i))-y1e*sin(-om*t(i));
		y1re=x1e*sin(-om*t(i))+y1e*cos(-om*t(i));


	    b1x=[x1rs x1re];
	    b1y=[y1rs y1re];

	    % plot([始点x,終点x],[始点y,終点y])
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	    title('回転座標系')
	    axis([-0.1,0.1,-0.1,0.1],'square');    %座標軸の設定

	    grid on; 
	    box on;
	 
	end

	subplot(1,2,1)	%	全体座標系
	xlabel('x (m)')
	ylabel('y (m)')
	subplot(1,2,2)	%	全体座標系
	xlabel('x (m)')
	ylabel('y (m)')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 12) 
    fname=strcat('rotatingdisk_pendulum_pen.fig');
    saveas(gcf,fname,'fig');

%---------------------------------

