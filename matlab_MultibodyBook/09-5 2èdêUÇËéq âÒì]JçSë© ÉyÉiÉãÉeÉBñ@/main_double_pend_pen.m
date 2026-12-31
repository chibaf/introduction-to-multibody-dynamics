% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l1 l2 Mr m1 m2 g k1  k2 c1 c2 kC

%---------------------------------
% ３：定数の定義
% definition of constant values

g=9.81;     %重力加速度

% body parameters
% 物体に関するパラメータ

m1=5;%振子1の質量
l1=1;%振子1の長さ/2
j1=m1*(2*l1)^2/12;  %振子1の慣性モーメント

m2=5;%振子2の質量
l2=1;%振子2の長さ/2
j2=m2*(2*l2)^2/12;  %振子2の慣性モーメント

% stiffness coefficient for penalty method
% ペナルティ法の剛性係数

kC=1e5; % テキストでこの値の影響を調べている

% stiffness and damping coefficients of spring and damper
% ばねの剛性係数とダンパの減衰係数

k1=4*pi^2*1*(j1+m1*l1^2);  %バネ1の弾性係数 振動数1Hz
c1=0.01*2*sqrt((j1+m1*l1^2)*k1);   %ダンパ1 減衰比0.01

k2=4*pi^2*1*(j2+m2*l2^2);  %バネ2の弾性係数 振動数1Hz
c2=0.01*2*sqrt((j2+m2*l2^2)*k2);   %ダンパ2 減衰比0.01

% case of simple pendulum with no spring and damper
% 単純振り子の場合（ばねとダンパ無し）

c1=0;
c2=0;
k1=0;
k2=0;

% mass matrix 
% 質量マトリックス

M=diag([m1 m1 j1 m2 m2 j2]);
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
tf=6;		% Integration end time
step=0.04;	% Integration step
ndat=(1/step)*tf;
 
%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,x]=ode45(@sub_2pend_pen,[t0:step:tf],y0);

for i = 1:length(t)  % subプログラム内で計算した拘束力の呼び出し
    [~,fC1(i,:),fC2(i,:)] = sub_2pend_pen(t(i),x(i,:));
end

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
    ylim([-15 5])

	subplot(2,1,2)
	plot(t,x(:,6),'r-')
	%legend('\theta2')
	xlabel('time (s)')
	ylabel('\theta_2 (rad)')
	grid on
    ylim([-15 5])

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('time_history.fig');
    saveas(gcf,fname,'fig');

% 拘束力      ジョイント部の拘束力
	for i=1:length(t)

		xC10=-l1*cos(x(i,3));  %　ボディ1重心からジョイント点A1までのベクトル
		yC10=-l1*sin(x(i,3));   %　ボディ1重心からジョイント点A1までのベクトル

		xC12=l1*cos(x(i,3));  %　ボディ1重心からジョイント点B1までのベクトル
		yC12=l1*sin(x(i,3));   %　ボディ1重心からジョイント点B1までのベクトル

		xC21=-l2*cos(x(i,6));  %　ボディ2重心からジョイント点A2までのベクトル
		yC21=-l2*sin(x(i,6));   %　ボディ2重心からジョイント点A2までのベクトル

		nC21(i,1)=xC21*fC2(i,5)-yC21*fC2(i,4);%  ジョイントA2の拘束力がでボディ2に与えるモーメント

		nC12(i,1)=xC12*fC2(i,2)-yC12*fC2(i,1);%　ジョイントB1の拘束力がボディ1に与えるモーメント

		nC10(i,1)=xC10*fC1(i,2)-yC10*fC1(i,1);%　ジョイントA1の拘束力がボディ1に与えるモーメント

	end

    Fc2=[fC2(:,4) fC2(:,5) fC2(:,6)-nC21(:,1)];  %　回転ジョイント部の拘束力  
    Fc1=[fC1(:,1) fC1(:,2) fC1(:,3)-nC10(:,1)-nC12(:,1)];   %　回転ジョイント部の拘束力
    
figure(4)
    subplot(3,1,1)
	plot(t,Fc1(:,1),'r-')
	%xlabel('time (s)')
	ylabel('Fcx (N)')
    %legend('Fcx1')
	grid on
    ylim([-1000 1000])
    yticks(-1000:500:1000)


	subplot(3,1,2)
	plot(t,Fc1(:,2),'r-')
	%xlabel('time (s)')
	ylabel('Fcy (N)')
    %legend('Fcy1')
	grid on
    ylim([-1000 2000])

	subplot(3,1,3)
	plot(t,Fc1(:,3),'r-')
	xlabel('time (s)')
	ylabel('Fcn (Nm)')
    %legend('Fcn1')
	grid on
    ylim([-400 600])

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('constraint_force1.fig');
    saveas(gcf,fname,'fig');

figure(5)
    subplot(3,1,1)
	plot(t,Fc2(:,1),'r-')
	%xlabel('time (s)')
	ylabel('Fcx (N)')
    %legend('Fcx2')
	grid on

	subplot(3,1,2)
	plot(t,Fc2(:,2),'r-')
	%xlabel('time (s)')
	ylabel('Fcy (N)')
    %legend('Fcy2')
	grid on

	subplot(3,1,3)
	plot(t,Fc2(:,3),'r-')
	xlabel('time (s)')
	ylabel('Fcn (Nm)')
    %legend('Fcn2')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('constraint_force2.fig');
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
		%if ( i==0.1 ) sleep(1);   %初回は1秒待機
		%else sleep(0.01); endif  #この数値でアニメーション速度を調整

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

	for i=1:25:n  %コマ送り    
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

    end

	xlabel('x (m)')
	ylabel('y (m)')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('pendulum_pen.fig');
    saveas(gcf,fname,'fig');

%---------------------------------

