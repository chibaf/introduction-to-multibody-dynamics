% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l1 l2 l3 d Mr m1 m2 m3 g 


%---------------------------------
% ３：定数の定義
% definition of constant values

% body parameters
% 物体に関するパラメータ

rou=1;              % body1～3の線密度
l1=0.025*sqrt(5);   % body1の長さ/2
l2=0.15;            % body2の長さ/2
l3=0.075;           % body3の長さ/2
d=0.05;
J1=rou*2*l1^3/3;    % body1の慣性モーメント
J2=rou*2*l2^3/3;    % body2の慣性モーメント
J3=rou*2*l3^3/3;    % body3の慣性モーメント
g=9.81;             % 重力加速度

% mass matrix 
% 質量マトリクス 

m1=rou*2*l1;        %body1の質量
m2=rou*2*l2;        %body2の質量
m3=rou*2*l3;        %body3の質量
M=diag([m1 m1 J1 m2 m2 J2 m3 m3 J3]);
Mr=inv(M);

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

theta(1)=pi/2;
px(1)=l1*cos(theta(1));
py(1)=l1*sin(theta(1));

theta(2)=pi;
px(2)=-2*d;
py(2)= 2*l1;

theta(3)=pi-acos(2/3);
px(3)=d+l3*cos(theta(3));
py(3)=  l3*sin(theta(3));

dtheta(1)=0;
dx(1)=0;
dy(1)=0;

dtheta(2)=0;
dx(2)=0;
dy(2)=0;

dtheta(3)=0;
dx(3)=0;
dy(3)=0;

x0=[px(1) py(1) theta(1) px(2) py(2) theta(2) px(3) py(3) theta(3) dx(1) dy(1) dtheta(1) dx(2) dy(2) dtheta(2) dx(3) dy(3) dtheta(3)];


%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;           % Integration start time
tf=2;           % Integration end time
step=0.004;     % Integration step
ndat=(1/step)*tf;


%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,x]=ode45('sub_three_link_aug_func',t0:step:tf,x0);

for i = 1:length(t)  %   subプログラム内で計算した拘束力の呼び出し
    [~,Qc(i,:)] = sub_three_link_aug_func(t(i),x(i,:));
end


%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)

    for i=1:9
	    subplot(3,3,i)
	    plot(t,x(:,i),'r-')
	    xlabel('time (s)')
	    ylabel(strcat('q(',num2str(i),')'))
	    grid on
    end
    
    subplot(3,3,1)
    ylabel('x1 (m)')
    subplot(3,3,2)
    ylabel('y1 (m)')
    subplot(3,3,3)
    ylabel('\theta1 (rad)')
    subplot(3,3,4)
    ylabel('x2 (m)')
    subplot(3,3,5)
    ylabel('y2 (m)')
    subplot(3,3,6)
    ylabel('\theta2 (rad)')
    subplot(3,3,7)
    ylabel('x1 (m)')
    subplot(3,3,8)
    ylabel('y3 (m)')
    subplot(3,3,9)
    ylabel('\theta1 (rad)')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14)
    fname=strcat('time_history.fig');
    saveas(gcf,fname,'fig');

% 拘束力 Qc

figure(7)
    subplot(3,1,1)
	plot(t,Qc(:,1),'r-')
	xlabel('time(s)')
	ylabel('Qc1x(N)')
	grid on

	subplot(3,1,2)
	plot(t,Qc(:,2),'r-')
	xlabel('time(s)')
	ylabel('Qc1y(N)')
	grid on

	subplot(3,1,3)
	plot(t,Qc(:,3),'r-')
	xlabel('time(s)')
	ylabel('Qc1\theta(N*m)')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14)

figure(8)
    subplot(3,1,1)
	plot(t,Qc(:,4),'r-')
	xlabel('time(s)')
	ylabel('Qc2x(N)')
	grid on

	subplot(3,1,2)
	plot(t,Qc(:,5),'r-')
	xlabel('time(s)')
	ylabel('Qc2y(N)')
	grid on

	subplot(3,1,3)
	plot(t,Qc(:,6),'r-')
	xlabel('time(s)')
	ylabel('Qc2\theta(N*m)')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14)

figure(9)
    subplot(3,1,1)
	plot(t,Qc(:,7),'r-')
	xlabel('time(s)')
	ylabel('Qc3x(N)')
	grid on

	subplot(3,1,2)
	plot(t,Qc(:,8),'r-')
	xlabel('time(s)')
	ylabel('Qc3y(N)')
	grid on

	subplot(3,1,3)
	plot(t,Qc(:,9),'r-')
	xlabel('time(s)')
	ylabel('Qc3\theta(N*m)')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14)
    

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(3)
writerObj = VideoWriter('three_link.mp4', 'MPEG-4'); % MP4書き出し
open(writerObj);

for i=1:5:n

	b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
	b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

	b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
	b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

	b3x=[x(i,7)-l3*cos(x(i,9)) x(i,7)+l3*cos(x(i,9))];
	b3y=[x(i,8)-l3*sin(x(i,9)) x(i,8)+l3*sin(x(i,9))];

	% plot([始点x,終点x],[始点y,終点y])

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	hold on
	plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], 'linewidth', 4); %線分のプロット
	plot( [b3x(1),b3x(2)], [b3y(1),b3y(2)], 'linewidth', 4); %線分のプロット
	hold off

	axis([-0.3 0.3 -0.3 0.3]);
	grid on; drawnow();

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14)
	frame = getframe;           % ★for maing movie
	writeVideo(writerObj,frame);% ★for maing movie


	xlabel('{\bf X}')
	ylabel('{\bf Y}')
end

    close(writerObj);% ★for maing movie


%---------------------------------
% ９：解析結果のコマ送り描画

figure(5)

for i=1:30:fix(n/5)

	b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
	b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

	b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
	b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

	b3x=[x(i,7)-l3*cos(x(i,9)) x(i,7)+l3*cos(x(i,9))];
	b3y=[x(i,8)-l3*sin(x(i,9)) x(i,8)+l3*sin(x(i,9))];

	% plot([始点x,終点x],[始点y,終点y])

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'b','linewidth', 4); %線分のプロット
	hold on
	plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], 'r','linewidth', 4); %線分のプロット
	plot( [b3x(1),b3x(2)], [b3y(1),b3y(2)], 'k','linewidth', 4); %線分のプロット

	axis([-0.3 0.3 -0.3 0.3]);
	grid on;

end

	xlabel('x(m)')
	ylabel('y(m)') 
	
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 18)
    fname=strcat('three_link_motion.fig');    %図の名前の定義
    saveas(gcf,fname,'fig');            %gcf(現在表示された図)をファイル名fnameでfig形式で保存


figure(6)

for i=1:50:101

	b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
	b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

	b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
	b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

	b3x=[x(i,7)-l3*cos(x(i,9)) x(i,7)+l3*cos(x(i,9))];
	b3y=[x(i,8)-l3*sin(x(i,9)) x(i,8)+l3*sin(x(i,9))];

	% plot([始点x,終点x],[始点y,終点y])

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'b','linewidth', 4); %線分のプロット
	hold on
	plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], 'r','linewidth', 4); %線分のプロット
	plot( [b3x(1),b3x(2)], [b3y(1),b3y(2)], 'k','linewidth', 4); %線分のプロット
    hold off

	axis([-0.3 0.3 -0.3 0.3]);
	grid on;

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14)
    fname=strcat('three_link_motion_i',num2str(i));    %図の名前の定義
    saveas(gcf,fname,'fig');            %gcf(現在表示された図)をファイル名fnameでfig形式で保存


% 	xlabel('{\bf X}')
% 	ylabel('{\bf Y}')
end

%---------------------------------------------------------------------------
