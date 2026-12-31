% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l1 l2 Mr m1 m2 g km cm om B theta10 theta1amp kC cC err_i_1 err_i_2 im

%---------------------------------
% ３：定数の定義
% definition of constant values

% body parameters
% 物体に関するパラメータ

m1=1;%振子1の質量
m2=1;%振子2の質量
l1=1;%振子1の長さ/2
l2=1.6;%振子2の長さ/2
J1=m1*(2*l1)^2/12;  %振子1の慣性モーメント
J2=m2*(2*l2)^2/12;  %振子2の慣性モーメント
g=9.81;     %重力加速度
err_i_1 = 0;
err_i_2 = 0;

% 不安定化
km = 3200;  % Kp
cm = 70;    % Kd
im = 320;   % Ki

% 安定化（100倍）
km = 320000;  % Kp
cm = 7000;    % Kd

om = 1;
theta10=30*pi/180;
theta1amp = 2*pi;

B = 1;

% stiffness coefficient for penalty method
% ペナルティ法の剛性係数
kC=1e6;
cC=0e4;
 
% mass matrix 
% 質量マトリクス 
Mdiag=[m1 m1 J1 m2 m2 J2];
M=diag(Mdiag);

Mr=inv(M);
 

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

theta(1)=30*pi/180;
px(1)=l1*cos(theta(1));
py(1)=l1*sin(theta(1));

dtheta(1)=0;
dx(1)=0;
dy(1)=0;

theta(2)=0;
px(2)=2*l1*cos(theta(1))+l2*cos(theta(2));
py(2)=2*l1*sin(theta(1))+l2*sin(theta(2));

dtheta(2)=0;
dx(2)=0;
dy(2)=0;
 
x0=[px(1) py(1) theta(1) px(2) py(2) theta(2) dx(1) dy(1) dtheta(1) dx(2) dy(2) dtheta(2)];

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;       % Integration start time
tf=6;       % Integration end time
step=0.01;  % Integration step
ndat=(1/step)*tf;

%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,x]=ode45(@sub_two_link_robot_arm_pen,[t0:step:tf],x0);

theta_r1 = 30*pi/180 + theta1amp*sin(om*t);
theta_r2 = asin( (B-2*l1*sin(theta_r1)) / (2*l2) );
tip_ry = 2*l1*sin(theta_r1)+2*l2*sin(theta_r2);
tip_rx = 2*l1*cos(theta_r1)+2*l2*cos(theta_r2);
tipx = 2*l1*cos(x(:,3))+2*l2*cos(x(:,6));
tipy = 2*l1*sin(x(:,3))+2*l2*sin(x(:,6));

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)
    subplot(4,1,1)
    plot(t,x(:,3),'r-')
    %legend('\theta1')
    %xlabel('time (s)')
    ylabel('\theta_1 (rad)')
    grid on
    ylim([-10 10])

    subplot(4,1,2)
    plot(t,x(:,6),'r-')
    %legend('\theta2')
    %xlabel('time (s)')
    ylabel('\theta_2 (rad)')
    grid on
    ylim([-0.5 1.5])
    
    subplot(4,1,3)
    plot(t,theta_r1-x(:,3),'r-')
    %legend('err_{\theta1}')
    %xlabel('time (s)')
    ylabel('error \theta_1 (rad)')
    grid on
    ylim([-0.2 0.2])

    subplot(4,1,4)
    plot(t,theta_r2-x(:,6),'r-')
    %legend('err_{\theta2}')
    xlabel('time (s)')
    ylabel('error \theta_2 (rad)')
    grid on
    ylim([-1e-2 1e-2])
    
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 10) 
    fname=strcat('Tip_1_om2.fig');
    saveas(gcf,fname,'fig');

figure(2)
    subplot(2,1,1)
    plot(t,tip_ry,'r-','LineWidth',1)
    hold on
    plot(t,tipy,'b--','LineWidth',1)
    hold off
    legend('Tip_{yref}','Tip_y')
    %xlabel('time (s)')
    ylabel('Tip y (m)')
    ylim([0 2])
    yticks(0:0.5:2)
    grid on
    
    subplot(2,1,2)
    plot(t,tip_rx,'r-','LineWidth',1)
    hold on
    plot(t,tipx,'b--','LineWidth',1)
    hold off
    legend('Tip_{xref}','Tip_x')
    xlabel('time (s)')
    ylabel('Tip x (m)')
    grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('Tip_2_om2.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(3)

    writerObj = VideoWriter('Tip_om2.mp4', 'MPEG-4'); % ★MP4書き出し
    open(writerObj);    % ★for maing movie

for i=1:10:n  %簡易アニメーション
	b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
	b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

	b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
	b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

	% plot([始点x,終点x],[始点y,終点y])

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	hold on
	plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], 'linewidth', 4); %線分のプロット
	hold off

	axis([-6 6 -6 6],'square');    %座標軸の設定
	grid on; drawnow();
	%if ( i==0.1 ) sleep(1);   %初回は1秒待機
	%else sleep(0.01); endif  #この数値でアニメーション速度を調整

    frame = getframe;           % ★for maing movie
    writeVideo(writerObj,frame);% ★for maing movie

end

    close(writerObj);% ★for maing movie

%---------------------------------
% ９：解析結果のコマ送り描画

figure(4)

for i=1:15:121  %コマ送り
	b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
	b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

	b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
	b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

	% plot([始点x,終点x],[始点y,終点y])

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)],'b', 'linewidth', 4); %線分のプロット
	hold on
	plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)],'r', 'linewidth', 4); %線分のプロット

	axis([-4 8 -6 6],'square');    %座標軸の設定
	grid on;

end

	xlabel('x(m)')
	ylabel('y(m)')
    
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('Tip_om2.fig');
    saveas(gcf,fname,'fig')
%---------------------------------
