% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global nb nid ni nd g l M_ID Q_ID ya om m c c3 Q

%---------------------------------
% ３：定数の定義
% definition of constant values

% body parameters
% 物体に関するパラメータ

nb=1;		% ボディ数
nid=3*nb;   % 全自由度
ni=1;       % 独立自由度
nd=nid-ni;  % 従属自由度

m=0.5;        % mass of pendulum

%l=0.1394;	% length of pendulum(m) stable
l=0.1031;	% length of pendulum(m) stable

c =5e-3;
c3=5e-3;

J=m*(2*l)^2/12;		% moment of inertia
g=9.81;	% gravitational acceleration

om=30*2*pi;	% 30Hz	stable

%ya=0.01;	% vertical excitation (m) unstable
ya=0.052;	% vertical excitation (m) stable

% mass matrix 
% 質量マトリクス 

M   =diag([m m J]);	%
M_ID=diag([J m m]);	% q_I,q_D順に並べ替える


%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

theta=70*pi/180;
dtheta=0;

ya0=ya*cos(0);
dya0=-om*ya*sin(0);

theta(1)=70*pi/180;
px(1)=l*cos(theta(1));
py(1)=l*sin(theta(1))+ya0;
dtheta(1)=0;
dx(1)=0.0;
dy(1)=0.0+dya0;

x_0=[px(1) py(1) theta(1) dx(1) dy(1) dtheta(1)];

x_I0=[theta(1) dtheta(1)];

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;       % Integration start time
tf=12;      % Integration end time
step=0.004; % Integration step
ndat=(1/step)*tf;

%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,x_I]=ode45(@sub_vertical_pend_elim,[t0:step:tf],x_I0);

q(:,1)=l*cos(x_I(:,1));	% x
q(:,2)=l*sin(x_I(:,1))+ya*sin(om*t(:));	% y
q(:,3)=x_I(:,1);		% φ

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history


figure(1)
    subplot(2,1,1)
    plot(t,q(:,1),'r-')
    %legend('px')
    %xlabel('time (s)')
    ylabel('x (m)')
    grid on
    ylim([-0.04 0.04])
    yticks(-0.04:0.02:0.04)

    subplot(2,1,2)
    plot(t,q(:,2),'r-')
    %legend('py')
    xlabel('time (s)')
    ylabel('y (m)')
    grid on
    ylim([0 0.2])
    yticks(0:0.05:0.2)

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('inverted pendulum_elim.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(2)

    writerObj = VideoWriter('vertical_pendulum_elim.mp4', 'MPEG-4'); % ★MP4書き出し
    open(writerObj);    % ★for maing movie

for i=1:fix(0.1*n)  %簡易アニメーション

	b1x=[q(i,1)-l*cos(q(i,3)) q(i,1)+l*cos(q(i,3))];
	b1y=[q(i,2)-l*sin(q(i,3)) q(i,2)+l*sin(q(i,3))];

	% plot([始点x,終点x],[始点y,終点y])

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	axis([-4*l,4*l,-4*l,4*l],'square');    %座標軸の設定
	grid on; drawnow();

	frame = getframe;           % ★for maing movie
	writeVideo(writerObj,frame);% ★for maing movie

end

	xlabel('x (m)')
	ylabel('y (m)')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    close(writerObj);% ★for maing movie

%---------------------------------
