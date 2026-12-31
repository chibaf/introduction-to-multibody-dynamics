% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global nb l M_ID Q_ID

%---------------------------------
% ３：定数の定義
% definition of constant values

% body parameters
% 物体に関するパラメータ

nb=1;		%ボディ数

m=5;        %振子の質量
l=1;        %振子の長さ/2
j=m*(2*l)^2/12;  %慣性モーメント
g=9.81;     %重力加速度

% mass matrix 
% 質量マトリクス 
M   =diag([m m j]);	%
M_ID=diag([j m m]);	% q_I,q_D順に並べ替える

% 外力マトリクス %
Q   =[0 -m*g 0]';		% 
Q_ID=[0 0 -m*g]';		% q_I,q_D順に並べ替える

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

theta(1)=-45*pi/180;
dtheta(1)=0;

x_I0=[theta(1) dtheta(1)]; % q_I,dq_Iのみ与えれば良い

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;       % Integration start time
tf=30;       % Integration end time
step=0.04;  % Integration step
ndat=(1/step)*tf;

%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

[t,x_I]=ode45(@sub_pend_elim,[t0:step:tf],x_I0);

n=length(t);

for i=1:n
	x(i,3)=x_I(i,1);
	x(i,1)=l*cos(x(i,3));
	x(i,2)=l*sin(x(i,3));
end

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

% time history
% 時刻歴

figure(1)
	subplot(3,1,1)
	    plot(t,x(:,1),'r-')
	    %xlabel('time (s)')
	    ylabel('x (m)')
	    yticks(-1:0.5:1)
	    grid on
	    
	subplot(3,1,2)
	    plot(t,x(:,2),'r-')
	    %xlabel('time (s)')
	    ylabel('y (m)')
	    ylim([-1 -0.7])
	    yticks(-1:0.1:-0.7)
	    grid on

	subplot(3,1,3)
	    plot(t,x(:,3),'r-')
	    xlabel('time (s)')
	    ylabel('\theta (rad)')
	    ylim([-2.5 -0.5])
	    yticks(-2.5:0.5:-0.5)
	    grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('time_history.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation



figure(2)
    writerObj = VideoWriter('pendulum.mp4', 'MPEG-4'); % MP4書き出し
    open(writerObj);

for i=1:3:0.3*n  %簡易アニメーション

    b1x=[x(i,1)-l*cos(x(i,3)) x(i,1)+l*cos(x(i,3))];
    b1y=[x(i,2)-l*sin(x(i,3)) x(i,2)+l*sin(x(i,3))];

    % plot([始点x,終点x],[始点y,終点y])

    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
    axis([-2,2,-2,2],'square');    %座標軸の設定
    grid on; drawnow();
    %if ( i==0.1 ) sleep(1);   %初回は1秒待機
    %else sleep(0.01); endif  %この数値でアニメーション速度を調整
 
 	frame = getframe;
	writeVideo(writerObj,frame);  
 
end

xlabel('x (m)')
ylabel('y (m)')

set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
close(writerObj);

%---------------------------------
% ９：解析結果のコマ送り描画

figure(3)

	for i=1:10:n  %簡易アニメーション    
		b1x=[x(i,1)-l*cos(x(i,3)) x(i,1)+l*cos(x(i,3))];  %棒の端点のx座標
		b1y=[x(i,2)-l*sin(x(i,3)) x(i,2)+l*sin(x(i,3))];  %棒の端点のy座標

		% plot([始点x,終点x],[始点y,終点y])

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
		hold on
		grid on;
		axis([-2,2,-2,2],'square');    %座標軸の設定

	end

	xlabel('x (m)')
	ylabel('y (m)')
	
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('pendulum elim motion.fig');
    saveas(gcf,fname,'fig');

%---------------------------------


