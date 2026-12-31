% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l Mr Q

%---------------------------------
% ３：定数の定義
% definition of constant values

g=9.81;     %重力加速度

% body parameters
% 物体に関するパラメータ

m=5;        %振子の質量
l=1;        %振子の長さ/2
J=m*(2*l)^2/12;  %慣性モーメント(重心回り)M*L^2/12=m*(2l)^2/12=m*l^2/3

% mass matrix 
% 質量マトリックス

M=diag([m m J]);
Mr=inv(M);

% external force vector
% 外力マトリックス

Q=[0 -m*g 0]';

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

theta(1)=-45*pi/180;
px(1)	=l*cos(theta(1));
py(1)	=l*sin(theta(1));
dtheta(1)=0;
dx(1)	=0.1;
dy(1)	=0.1;

y0=[px(1) py(1) theta(1) dx(1) dy(1) dtheta(1)];

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;       % Integration start time
tf=3;       % Integration end time
step=0.04;  % Integration step
ndat=(1/step)*tf;

%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される


[t,x]=ode45(@sub_pend_aug,[t0:step:tf],y0);

for i = 1:length(t)  % subプログラム内で計算した拘束力の呼び出し
    [~,Qc(i,:)] = sub_pend_aug(t(i),x(i,:));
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
    yticks(-1:0.5:1)

	subplot(3,1,2)
	plot(t,x(:,2),'r-')
	%legend('y')
	%xlabel('time (s)')
	ylabel('y (m)')
	grid on
    ylim([-1 -0.7])
    yticks(-1:0.1:-0.7)

	subplot(3,1,3)
	plot(t,x(:,3),'r-')
	%legend('\theta')
	xlabel('time (s)')
	ylabel('\theta (rad)')
	grid on
    ylim([-2.5 -0.5])
    yticks(-2.5:0.5:-0.5)

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('time_history.fig');
    saveas(gcf,fname,'fig');


%-------------
% 理論解

J1=J+m*l^2;
p=sqrt(m*g*l/J1);
T=1/(p/(2*pi)); %理論周期

% 回転ジョイント部の拘束力        ジョイント部の拘束力を計算

for i=1:length(t)

    xC=-l*cos(x(i,3));  %  　重心から端点までのベクトル
    yC=-l*sin(x(i,3));  %  　重心から端点までのベクトル

    nC(i,1)=xC*Qc(i,2)-yC*Qc(i,1);%  　拘束力による重心回りのモーメント
    
end

    Fc=[Qc(:,1) Qc(:,2) Qc(:,3)-nC(:,1)];%  　回転ジョイント部の拘束力

figure(4)
    subplot(3,1,1)
	plot(t,Fc(:,1),'r-')
	%xlabel('time (s)')
	ylabel('f_x^{(C) (N)')
    %legend('f_x^(C)')
	grid on
    ylim([-30 30])
    yticks(-30:15:30)

	subplot(3,1,2)
	plot(t,Fc(:,2),'r-')
	%xlabel('time (s)')
	ylabel('f_y^{(C)} (N)')
    %legend('f_y^(C)')
	grid on
    ylim([20 80])
    yticks(20:20:80)

	subplot(3,1,3)
	plot(t,Fc(:,3),'r-')
	xlabel('time (s)')
	ylabel('n_c (Nm)')
    ylim([-0.1 0.1])
    %legend('Fcn')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('constraint force.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(2)
	writerObj = VideoWriter('pendulum.mp4', 'MPEG-4'); % MP4書き出し
	open(writerObj);

	for i=1:n  %簡易アニメーション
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

	close(writerObj);

%---------------------------------
% ９：解析結果のコマ送り描画

figure(3)

	for i=1:10:n  %コマ送り   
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
    fname=strcat('pendulum.fig');
    saveas(gcf,fname,'fig');

%---------------------------------

