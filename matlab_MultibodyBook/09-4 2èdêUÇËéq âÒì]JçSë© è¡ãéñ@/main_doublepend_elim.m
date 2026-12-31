% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global nb nid ni nd l1 l2 M_ID Q_ID

%---------------------------------
% ３：定数の定義
% definition of constant values

% body parameters
% 物体に関するパラメータ

nb=2;		% ボディ数
nid=3*nb;   % 全自由度
ni=2;       % 独立自由度
nd=nid-ni;  % 従属自由度

m1=5;			%振子1の質量
m2=5;			%振子2の質量
l1=1;			%振子1の長さ/2
l2=1;			%振子2の長さ/2
j1=m1*(2*l1)^2/12;	%振子1の慣性モーメント
j2=m2*(2*l2)^2/12;	%振子2の慣性モーメント
g=9.81;         %重力加速度

% k1=4*pi^2*1*(j1+m1*l1^2);		%バネ1の弾性係数 振動数1Hz
% c1=0.01*2*sqrt((j1+m1*l1^2)*k1);	%ダンパ1 減衰比0.01
% 
% k2=4*pi^2*1*(j2+m2*l2^2);		%バネ2の弾性係数 振動数1Hz
% c2=0.01*2*sqrt((j2+m2*l2^2)*k2);%ダンパ2 減衰比0.01

%単純振り子の場合
c1=0;
c2=0;
k1=0;
k2=0;

% mass matrix 
% 質量マトリクス 
M   =diag([m1 m1 j1 m2 m2 j2]);	%
M_ID=diag([j1 j2 m1 m1 m2 m2]);	% q_I,q_D順に並べ替える


% external force vector
% 外力マトリックス
Q   =[0 -m1*g 0  0      -m2*g 0]';% 
Q_ID=[0 0     0  -m1*g  0     -m2*g]';% q_I,q_D順に並べ替える

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

theta(1)=80*pi/180;
theta(2)=80*pi/180;
dtheta(1)=0;
dtheta(2)=0;
 
x_I0=[theta(1) theta(2) dtheta(1) dtheta(2)];

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;       % Integration start time
tf=6;       % Integration end time
step=0.04;  % Integration step
ndat=(1/step)*tf;

%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,x_I]=ode45(@sub_2pend_elim,[t0:step:tf],x_I0);

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)
    subplot(2,1,1)
    plot(t,x_I(:,1),'r-')
    %legend('\theta1')
    %xlabel('time(s)')
    ylabel('\theta_1 (rad)')
    grid on
    ylim([-15 5])

    subplot(2,1,2)
    plot(t,x_I(:,2),'r-')
    %legend('\theta2')
    xlabel('time(s)')
    ylabel('\theta_2 (rad)')
    grid on
    ylim([-15 5])

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('time_history.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(2)
writerObj = VideoWriter('doublependulum elim.mp4', 'MPEG-4'); % MP4書き出し
open(writerObj);

%for i=1:n  %簡易アニメーション
for i=1:100  %簡易アニメーション
	x(i,3)=x_I(i,1);
	x(i,1)=l1*cos(x(i,3));
	x(i,2)=l1*sin(x(i,3));
	x(i,6)=x_I(i,2);
	x(i,4)=x(i,1)+l1*cos(x(i,3))+l2*cos(x(i,6));
	x(i,5)=x(i,2)+l1*sin(x(i,3))+l2*sin(x(i,6));
    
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

for i=1:25:n  %簡易アニメーション
	x(i,3)=x_I(i,1);
	x(i,1)=l1*cos(x(i,3));
	x(i,2)=l1*sin(x(i,3));
	x(i,6)=x_I(i,2);
	x(i,4)=x(i,1)+l1*cos(x(i,3))+l2*cos(x(i,6));
	x(i,5)=x(i,2)+l1*sin(x(i,3))+l2*sin(x(i,6));
    
	b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
	b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

	b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
	b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

	% plot([始点x,終点x],[始点y,終点y])

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	hold on
	plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], 'linewidth', 4); %線分のプロット

	axis([-4.5 4.5 -4.5 4.5],'square');    %座標軸の設定
    grid on


end

	xlabel('x (m)')
	ylabel('y (m)')
	
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 16) 
    fname=strcat('doublependulum elim.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
