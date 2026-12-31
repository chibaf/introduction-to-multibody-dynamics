% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l1 l2 Mr m1 m2 g krs1 krs2 crs1 crs2 kC theta10

%---------------------------------
% ３：定数の定義
% definition of constant values

g=9.81;     %重力加速度
theta10=pi/2; %theta1のつり合い角度

% body parameters
% 物体に関するパラメータ

m1=5;%振子1の質量
l1=1;%振子1の長さ/2
J1=m1*(2*l1)^2/12;  %振子1の慣性モーメント

m2=5;%振子2の質量
l2=1;%振子2の長さ/2
J2=m2*(2*l2)^2/12;  %振子2の慣性モーメント

% stiffness coefficient for penalty method
% ペナルティ法の剛性係数

kC=1e6;

% stiffness and damping coefficients of spring and damper
% ばねの剛性係数とダンパの減衰係数

krs1=100;  
crs1=10;  

krs2=50;
crs2=5;   

% case of simple pendulum with no spring and damper
% 単純振り子の場合（ばねとダンパ無し）

crs1=0;
crs2=0;
krs1=0;
krs2=0;
 
% mass matrix 
% 質量マトリックス

M=diag([m1 m1 J1 m2 m2 J2]);
Mr=inv(M);

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

theta(1)=80*pi/180;
px(1)=l1*cos(theta(1));
py(1)=l1*sin(theta(1));

dtheta(1)=0;
dx(1)=0;
dy(1)=0;

theta(2)=80*pi/180;
px(2)=2*l1*cos(theta(1))+l2*cos(theta(2));
py(2)=2*l1*sin(theta(1))+l2*sin(theta(2));

dtheta(2)=0;
dx(2)=0;
dy(2)=0;
 
y0=[px(1) py(1) theta(1) px(2) py(2) theta(2) dx(1) dy(1) dtheta(1) dx(2) dy(2) dtheta(2)];

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;		% Integration start time
tf=3;		% Integration end time
step=0.04;	% Integration step
ndat=(1/step)*tf;

%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,x]=ode45(@sub_2pend_pen,[t0:step:tf],y0); 

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)
	subplot(2,1,1)
	plot(t,x(:,3),'r-')
	%legend('\theta1')
	%xlabel('time (s)')
	ylabel('\theta_1 (rad)') 
	grid on
    ylim([-5 2])
    yticks([-5:1:2])

	subplot(2,1,2)
	plot(t,x(:,6),'r-')
	%legend('\theta2')
	xlabel('time (s)')
	ylabel('\theta_2 (rad)') 
	grid on
    ylim([-8 4])

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('doublependulum pen.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(2)

	writerObj = VideoWriter('pendulum_penarty.mp4', 'MPEG-4'); % ★MP4書き出し
	open(writerObj);    % ★for maing movie

	for i=1:n  %簡易アニメーション
		b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
		b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

		b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
		b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

		% plot([始点x,終点x],[始点y,終点y])

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
		hold on
		plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], 'linewidth', 4); %線分のプロット
		hold off

		axis([-4.5 4.5 -4.5 4.5],'square');    %座標軸の設定
		grid on; drawnow();

		frame = getframe;           % ★for maing movie
		writeVideo(writerObj,frame);% ★for maing movie
    end

	xlabel('x (m)')
	ylabel('y (m)')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 

	close(writerObj);% ★for maing movie
    
%---------------------------------
% ９：解析結果のコマ送り描画
figure(3)

	for i=1:10:n

		b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];  %棒の端点のx座標
		b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];  %棒の端点のy座標
        b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
		b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];
		% plot([始点x,終点x],[始点y,終点y])

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
		hold on
		plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], 'linewidth', 4); %線分のプロット
		grid on;
		axis([-4.5,4.5,-4.5,4.5],'square');    %座標軸の設定

		xlabel('x (m)')
		ylabel('y (m)')

	    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
	
	end
%---------------------------------

