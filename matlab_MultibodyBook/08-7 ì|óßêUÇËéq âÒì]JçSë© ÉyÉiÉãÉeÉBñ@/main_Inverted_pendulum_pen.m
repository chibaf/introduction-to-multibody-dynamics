% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l Mr kC om ya c c3 m g 

%---------------------------------
% ３：定数の定義
% definition of constant values

% body parameters
% 物体に関するパラメータ

m=0.5;

c =5e-3;    %並進運動の減衰係数
c3=5e-3;    %回転運動の減衰係数

%ya=0.01;	% vertical excitation (m) 
ya=0.052;	% vertical excitation (m) stable

%l=0.1394;	% length of pendulum(m)
l=0.1031;	% length of pendulum(m) stable

J=m*(2*l)^2/12;		% moment of inertia
g=9.81;     

om=30*2*pi;	% 30Hz	stable

% ペナルティ法 剛性 
kC=1e7;

% mass matrix 
% 質量マトリクス 

M   =diag([m m J]);	%

Mr=inv(M);

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

ya0=ya*cos(0);
dya0=-om*ya*sin(0);

theta(1)=70*pi/180;
px(1)=l*cos(theta(1));
py(1)=l*sin(theta(1))+ya0;
dtheta(1)=0;
dx(1)=0.0;
dy(1)=0.0+dya0;

y0=[px(1) py(1) theta(1) dx(1) dy(1) dtheta(1)];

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


[t,x]=ode45(@sub_Inverted_pendulum_pen,[t0:step:tf],y0);

for i = 1:length(t)  %   subプログラム内で計算した拘束力の呼び出し
    [~,fC(i,:)] = sub_Inverted_pendulum_pen(t(i),x(i,:));
end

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
    ylim([-0.04 0.04])
    yticks(-0.04:0.02:0.04)
    
    subplot(3,1,2)
    plot(t,x(:,2),'r-')
    %legend('y')
    %xlabel('time (s)')
    ylabel('y (m)')
    grid on

    subplot(3,1,3)
    plot(t,x(:,3),'r-')
    %legend('\theta')
    xlabel('time (s)')
    ylabel('\theta (rad)')
    grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %  
    fname=strcat('Inverted_pendulum_penalty.fig');
    saveas(gcf,fname,'fig');

figure(4)
    subplot(2,1,1)
    plot(t,x(:,1),'r-')
    %legend('x')
    %xlabel('time (s)')
    ylabel('x (m)')
    grid on
    ylim([-0.04 0.04])
    yticks(-0.04:0.02:0.04)

    subplot(2,1,2)
    plot(t,x(:,2),'r-')
    %legend('y')
    xlabel('time (s)')
    ylabel('y (m)')
    grid on
    ylim([0 0.2])
    yticks(0:0.05:0.2)
    
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %  
    fname=strcat('Inverted_pendulum_penalty2.fig');
    saveas(gcf,fname,'fig');    


% 拘束力        ジョイント部の拘束力
figure(3)
    subplot(3,1,1)
	plot(t,fC(:,1),'r-')
	xlabel('time (s)')
	ylabel('Fcx (N)')
    %legend('Fcx1')
	grid on

	subplot(3,1,2)
	plot(t,fC(:,2),'r-')
	xlabel('time (s)')
	ylabel('Fcy (N)')
    %legend('Fcy1')
	grid on

	subplot(3,1,3)
	plot(t,fC(:,3),'r-')
	xlabel('time (s)')
	ylabel('Fcn (Nm)')
    %legend('Fcn1')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 12) %  
    fname=strcat('constraint_force.fig');
    saveas(gcf,fname,'fig');  
    
%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(2)

    writerObj = VideoWriter('Inverted_pendulum_penalty.mp4', 'MPEG-4');
    open(writerObj);    

for i=1:500   
    b1x=[x(i,1)-l*cos(x(i,3)) x(i,1)+l*cos(x(i,3))];
    b1y=[x(i,2)-l*sin(x(i,3)) x(i,2)+l*sin(x(i,3))];
    
    
    plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); 
	axis([-4*l,4*l,-4*l,4*l],'square');    %座標軸の設定
    grid on; drawnow();


    frame = getframe;           
    writeVideo(writerObj,frame);
end

	xlabel('x (m)')
	ylabel('y (m)')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %  
    close(writerObj);

%----------------------------------------------------------------------
 