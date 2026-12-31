% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l Mr Qg krs crs isign_rot_spring theta_s0 theta_g theta_loc_s

%---------------------------------
% ３：定数の定義
% definition of constant values

g=9.81;     %重力加速度

% body parameters
% 物体に関するパラメータ

m=5;        %振子の質量
l=1;        %振子の長さ/2
J=m*(2*l)^2/12;  %慣性モーメント(重心回り)M*L^2/12=m*(2l)^2/12=m*l^2/3

%
% 回転ばね・ダンパ要素

krs=100;
crs=10;

isign_rot_spring=1;	% 位置関係 
					% body angle > ground angle:  1
					% body angle < ground angle: -1


theta_s0=pi/3;	% ばねダンパ要素の自然角度

theta_g=-pi/4;	% グランド側固定角度
theta_loc_s=-pi/10; % 物体座標内のばね接続角度

% mass matrix 
% 質量マトリックス

M=diag([m m J]);
Mr=inv(M);

% external force vector
% 外力マトリックス

Qg=[0 -m*g 0]';

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

theta(1)=-45*pi/180;
px(1)	=l*cos(theta(1));
py(1)	=l*sin(theta(1));
dtheta(1)=0;
dx(1)	=0.1;
dy(1)	=0.1;

y_0=[px(1) py(1) theta(1) dx(1) dy(1) dtheta(1)];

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

[t,x]=ode45(@sub_pend_aug_func,[t0:step:tf],y_0);

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)
	subplot(3,1,1)
	plot(t,x(:,1),'r-')
	%legend('x')
	xlabel('time (s)')
	ylabel('x (m)')
	grid on
    ylim([0.7 1.1])
    yticks([0.7:0.1:1.1])

	subplot(3,1,2)
	plot(t,x(:,2),'r-')
	%legend('y')
	xlabel('time (s)')
	ylabel('y (m)')
	grid on
    ylim([-1 1])
    yticks([-1:0.5:1])

	subplot(3,1,3)
	plot(t,x(:,3),'r-')
	%legend('\theta')
	xlabel('time (s)')
	ylabel('\theta (rad)')
	grid on
    ylim([-1 1])
    yticks([-1:0.5:1])

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 12) %  
    fname=strcat('time_history.fig');    %図の名前の定義  
    saveas(gcf,fname,'fig');            %gcf(現在表示された図)をファイル名fnameでfig形式で保存

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(2)
	writerObj = VideoWriter('pendulum.mp4', 'MPEG-4'); % MP4書き出し
	open(writerObj);

for i=1:n 
		b1x=[x(i,1)-l*cos(x(i,3)) x(i,1)+l*cos(x(i,3))];
		b1y=[x(i,2)-l*sin(x(i,3)) x(i,2)+l*sin(x(i,3))];

		% plot([始点x,終点x],[始点y,終点y])

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-b', 'linewidth', 4); %線分のプロット

		hold on

		% グラウンド固定のばね接続部の描画

		b1x=[0 0.3*l*cos(theta_g)];
		b1y=[0 0.3*l*sin(theta_g)];

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-k', 'linewidth', 2); %線分のプロット

		% 物体固定のばね接続部の描画

		b1x=[x(i,1)-l*cos(x(i,3)) x(i,1)-l*cos(x(i,3))+0.3*l*cos(x(i,3)+theta_loc_s)];
		b1y=[x(i,2)-l*sin(x(i,3)) x(i,2)-l*sin(x(i,3))+0.3*l*sin(x(i,3)+theta_loc_s)];

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-b', 'linewidth', 3); %線分のプロット


		% 回転ばねの描画

		n_spring=5;

		spring_e=x(i,3)+theta_loc_s;
		spring_s=theta_g;
		d_spring=(spring_e-spring_s)/n_spring;

		for is=1:n_spring

			b1x=[0.2*l*cos(spring_s+d_spring*(is-1)) 0.2*l*cos(spring_s+d_spring*is)];
			b1y=[0.2*l*sin(spring_s+d_spring*(is-1)) 0.2*l*sin(spring_s+d_spring*is)];

			plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-r', 'linewidth', 4); %線分のプロット
		end

		axis([-2,2,-2,2],'square');    %座標軸の設定
		grid on; drawnow();
		%if ( i==0.1 ) sleep(1);   %初回は1秒待機
		%else sleep(0.01); endif  %この数値でアニメーション速度を調整

			frame = getframe;
		writeVideo(writerObj,frame);  

		hold off

	end

	close(writerObj);

%---------------------------------
% ９：解析結果のコマ送り描画

figure(3)

for i=1:3:30  %簡易アニメーション
		b1x=[x(i,1)-l*cos(x(i,3)) x(i,1)+l*cos(x(i,3))];
		b1y=[x(i,2)-l*sin(x(i,3)) x(i,2)+l*sin(x(i,3))];

		% plot([始点x,終点x],[始点y,終点y])

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-b', 'linewidth', 4); %線分のプロット

		hold on

		% グラウンド固定のばね接続部の描画

		b1x=[0 0.3*l*cos(theta_g)];
		b1y=[0 0.3*l*sin(theta_g)];

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-k', 'linewidth', 2); %線分のプロット

		% 物体固定のばね接続部の描画

		b1x=[x(i,1)-l*cos(x(i,3)) x(i,1)-l*cos(x(i,3))+0.3*l*cos(x(i,3)+theta_loc_s)];
		b1y=[x(i,2)-l*sin(x(i,3)) x(i,2)-l*sin(x(i,3))+0.3*l*sin(x(i,3)+theta_loc_s)];

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-b', 'linewidth', 3); %線分のプロット


		% 回転ばねの描画

		n_spring=5;

		spring_e=x(i,3)+theta_loc_s;
		spring_s=theta_g;
		d_spring=(spring_e-spring_s)/n_spring;

		for is=1:n_spring

			b1x=[0.2*l*cos(spring_s+d_spring*(is-1)) 0.2*l*cos(spring_s+d_spring*is)];
			b1y=[0.2*l*sin(spring_s+d_spring*(is-1)) 0.2*l*sin(spring_s+d_spring*is)];

			plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-r', 'linewidth', 4); %線分のプロット
		end

		axis([-2,2,-2,2],'square');    %座標軸の設定
		grid on; drawnow();

end

	xlabel('x(m)')
	ylabel('y(m)')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %  
    fname=strcat('planar rotating bar motion.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
