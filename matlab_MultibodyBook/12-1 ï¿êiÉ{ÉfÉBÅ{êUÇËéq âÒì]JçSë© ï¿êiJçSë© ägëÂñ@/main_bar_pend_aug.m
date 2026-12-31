% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all
%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l1 l2 Mr m1 m2 g kts lts0 

%---------------------------------
% ３：定数の定義
% definition of constant values

g=9.81;     %重力加速度

% body parameters
% 物体に関するパラメータ

m1=1;%振子1の質量
m2=5;%振子2の質量
l1=2;%振子1の長さ/2
l2=4;%振子2の長さ/2
J1=m1*l1^2/3;  %振子1の慣性モーメント
J2=m2*l2^2/3;  %振子2の慣性モーメント

kts=(2*pi^2)*5*(J1+m1*l1^2);  %バネ1の弾性係数 振動数5Hz
lts0=3;%ばねの自然長

% mass matrix 
% 質量マトリクス 

M=diag([m1 m1 J1 m2 m2 J2]);
Mr=inv(M);
 
%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

theta(1)=0;
px(1)=4;
py(1)=0;

theta(2)=-pi/3;
px(2)=px(1)+l2*cos(theta(2));
py(2)=py(1)+l2*sin(theta(2));

dtheta(1)=0;
dx(1)=0;
dy(1)=0;

dtheta(2)=0;
dx(2)=0;
dy(2)=0;

x0=[px(1) py(1) theta(1) px(2) py(2) theta(2) dx(1) dy(1) dtheta(1) dx(2) dy(2) dtheta(2)];

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;       % Integration start time
tf=8;       % Integration end time
step=0.01;  % Integration step
ndat=(1/step)*tf;

%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,x]=ode45(@sub_bar_pend_aug,[t0:step:tf],x0);

for i = 1:length(t)  % subプログラム内で計算した拘束力の呼び出し
    [~,Qc(i,:)] = sub_bar_pend_aug(t(i),x(i,:));
end

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)
	subplot(3,1,1)
	plot(t,x(:,1),'r-')
	%legend('x1')
	% xlabel('time (s)')
	ylabel('x_1(m)')
	grid on

	subplot(3,1,2)
	plot(t,x(:,2),'r-')
	%legend('y1')
	%xlabel('time (s)')
	ylabel('y_1(m)')
	ylim([-0.1 0.1])
	grid on

	subplot(3,1,3)
	plot(t,x(:,6),'r-')
	%legend('\theta2')
	xlabel('time (s)')
	ylabel('\theta_2(rad)')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14)
	fname=strcat('time history.fig');
	saveas(gcf,fname,'fig');

% 拘束力 Qc

figure(5)
    subplot(3,1,1)
	plot(t,Qc(:,1),'r-')
	xlabel('time (s)')
	ylabel('Qc1x (N)')
	grid on

	subplot(3,1,2)
	plot(t,Qc(:,2),'r-')
	xlabel('time (s)')
	ylabel('Qc1y (N)')
	grid on

	subplot(3,1,3)
	plot(t,Qc(:,3),'r-')
	xlabel('time (s)')
	ylabel('Qc1\theta (Nm)')
	grid on
    
figure(6)
    subplot(3,1,1)
	plot(t,Qc(:,4),'r-')
	xlabel('time (s)')
	ylabel('Qc2x (N)')
	grid on

	subplot(3,1,2)
	plot(t,Qc(:,5),'r-')
	xlabel('time (s)')
	ylabel('Qc2y (N)')
	grid on

	subplot(3,1,3)
	plot(t,Qc(:,6),'r-')
	xlabel('time (s)')
	ylabel('Qc2\theta (Nm)')
	grid on    

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(3)
    writerObj = VideoWriter('bar_pend.mp4', 'MPEG-4'); % MP4書き出し
    open(writerObj);

for i=1:5:n  %簡易アニメーション

	% plot([始点x,終点x],[始点y,終点y])

	b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
	b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-b','linewidth', 5); %線分のプロット
	hold on

	b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
	b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

	plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], '-g','linewidth', 5); %線分のプロット

	bkx=[0 x(i,1)-l1*cos(x(i,3))];
	bky=[0 x(i,2)-l1*sin(x(i,3))];

	plot( [bkx(1),bkx(2)], [bky(1),bky(2)], '-r','linewidth', 3); %線分のプロット

	hold off

	axis([-5 15 -10 10],'square');    %座標軸の設定
	grid on; drawnow();
	
	frame = getframe;           % ★for maing movie
	writeVideo(writerObj,frame);% ★for maing movie
end

close(writerObj);% ★for maing movie

%---------------------------------
% ９：解析結果のコマ送り描画

figure(4)

for i=1:100:fix(n/2)  %コマ送り

	% plot([始点x,終点x],[始点y,終点y])

	b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
	b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-b','linewidth', 5); %線分のプロット
	hold on

	b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
	b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

	plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], '-g','linewidth', 5); %線分のプロット

	bkx=[0 x(i,1)-l1*cos(x(i,3))];
	bky=[0 x(i,2)-l1*sin(x(i,3))];

	plot( [bkx(1),bkx(2)], [bky(1),bky(2)], '-r','linewidth', 3); %線分のプロット

	axis([-5 15 -10 10],'square');    %座標軸の設定
	grid on; drawnow();
	
end

	xlabel('x(m)')
	ylabel('y(m)') 

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 18) 
    fname=strcat('bar_pend_motion.fig');
    saveas(gcf,fname,'fig');

%---------------------------------------------------------------------------
