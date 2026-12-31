% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l1 l2 theta10 theta1amp theta20 theta2amp  om

%---------------------------------
% ３：定数の定義
% definition of constant values

% body parameters
% 物体に関するパラメータ

nbody=2;
n=3*nbody;

l1=1;			%振子1の長さ/2
l2=1;			%振子2の長さ/2

theta10		=0;     %運動学で与えるtheta1の中心角度
theta1amp	=pi/4;  %運動学で与えるtheta1の振幅

theta20		=pi/6;  %運動学で与えるtheta2の中心角度
theta2amp	=-pi/4; %運動学で与えるtheta2の振幅

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

theta(1)=theta10;
theta(2)=theta20;
px(1)=l1*cos(theta(1));
py(1)=l1*sin(theta(1));
px(2)=px(1)+l1*cos(theta(1))+l2*cos(theta(2));
py(2)=py(1)+l1*sin(theta(1))+l2*sin(theta(2));

q=[px(1) py(1) theta(1) px(2) py(2) theta(2)];

%---------------------------------
% ５：運動学解析に関するパラメータの定義
% time parameters

% 配位変化

ncycle=3;
tend=10;
om=ncycle/tend*(2*pi);    %=0.6pi
t=[0:0.01:tend];

%---------------------------------
% ６：運動学解析の実行
% mechanics

ndat=length(t);

for i=1:ndat

	[q,v,a]=sub_mechanics_2pend(q,t(i));

	tdat(i)=t(i);
	qdat(i,:)=q;
	vdat(i,:)=v;
	adat(i,:)=a;

end

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

% 配位
figure(1)

    for i=1:n
    	subplot(nbody,3,i)
    	plot(tdat,qdat(:,i),'r-')
    	grid on
    end

    subplot(nbody,3,1)
    title('x (m)')
    subplot(nbody,3,2)
    title('y (m)')
    subplot(nbody,3,3)
    title('\theta (rad)')

    for i=4:n
    	subplot(nbody,3,i)
    	xlabel('time (s)')
    end

    subplot(nbody,3,1)
    ylabel('body 1')    
    subplot(nbody,3,4)
    ylabel('body 2')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('pend_configration.fig');
    saveas(gcf,fname,'fig');

% 速度
figure(2)

    for i=1:n
    	subplot(nbody,3,i)
    	plot(tdat,vdat(:,i),'r-')
	    grid on
    end

    subplot(nbody,3,1)
    title('dx/dt (m/s)')
    subplot(nbody,3,2)
    title('dy/dt (m/s)')
    subplot(nbody,3,3)
    title('d\theta/dt (rad/s)')

    for i=4:n
    	subplot(nbody,3,i)
    	xlabel('time (s)')
    end

    subplot(nbody,3,1)
    ylabel('body 1')    
    subplot(nbody,3,4)
    ylabel('body 2')
    
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('pend_velocity.fig');
    saveas(gcf,fname,'fig');


% 加速度
figure(3)

    for i=1:n
    	subplot(nbody,3,i)
	    plot(tdat,adat(:,i),'r-')
	    grid on
    end

    subplot(nbody,3,1)
    title('d^2 x/dt^2 (m/s^2)')
    subplot(nbody,3,2)
    title('d^2 y/dt^2 (m/s^2)')
    subplot(nbody,3,3)
    title('d^2 \theta/dt^2 (rad/s^2)')

    for i=4:n
    	subplot(nbody,3,i)
    	xlabel('time (s)')
    end

    subplot(nbody,3,1)
    ylabel('body 1')    
    subplot(nbody,3,4)
    ylabel('body 2')    
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('pend_acc.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(4)
	writerObj = VideoWriter('pendulum_mechanics.mp4', 'MPEG-4'); % MP4書き出し
	open(writerObj);

	for i=1:10:n  %簡易アニメーション
		b1x=[qdat(i,1)-l1*cos(qdat(i,3)) qdat(i,1)+l1*cos(qdat(i,3))];
		b1y=[qdat(i,2)-l1*sin(qdat(i,3)) qdat(i,2)+l1*sin(qdat(i,3))];

		b2x=[qdat(i,4)-l2*cos(qdat(i,6)) qdat(i,4)+l2*cos(qdat(i,6))];
		b2y=[qdat(i,5)-l2*sin(qdat(i,6)) qdat(i,5)+l2*sin(qdat(i,6))];

		% plot([始点x,終点x],[始点y,終点y])

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
		hold on
		plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], 'linewidth', 4); %線分のプロット
		hold off

		axis([-4.5 4.5 -4.5 4.5],'square');    %座標軸の設定
		grid on; drawnow();
		%if ( i==0.1 ) sleep(1);   %初回は1秒待機
		%else sleep(0.01); endif  #この数値でアニメーション速度を調整

	    frame = getframe;           % ★for maing movie
	    writeVideo(writerObj,frame);% ★for maing movie

	end

	close(writerObj);% ★for maing movie

%---------------------------------
% ９：解析結果のコマ送り描画

figure(5)

	for i=1:40:241 %簡易アニメーション
		b1x=[qdat(i,1)-l1*cos(qdat(i,3)) qdat(i,1)+l1*cos(qdat(i,3))];
		b1y=[qdat(i,2)-l1*sin(qdat(i,3)) qdat(i,2)+l1*sin(qdat(i,3))];

		b2x=[qdat(i,4)-l2*cos(qdat(i,6)) qdat(i,4)+l2*cos(qdat(i,6))];
		b2y=[qdat(i,5)-l2*sin(qdat(i,6)) qdat(i,5)+l2*sin(qdat(i,6))];

		% plot([始点x,終点x],[始点y,終点y])

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
		hold on
		plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], 'linewidth', 4); %線分のプロット
		

		axis([-4.5 4.5 -4.5 4.5],'square');    %座標軸の設定
		grid on; drawnow();

    end

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('pendulum_mechanics.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
