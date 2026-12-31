% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


%---------------------------------
% １：ワークスペースの初期化，図の初期化


clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l1 l2 Mr m1 m2 g krs crs isign_rot_spring theta_s0 theta_g theta_loc_s theta_loc_si theta_loc_sj

%---------------------------------
% ３：定数の定義
% definition of constant values

g=9.81;     %重力加速度

% body parameters
% 物体に関するパラメータ

m1=5;			%振子1の質量
m2=5;			%振子2の質量
l1=1;			%振子1の長さ/2
l2=1;			%振子2の長さ/2
J1=m1*(2*l1)^2/12;	%振子1の慣性モーメント
J2=m2*(2*l2)^2/12;	%振子2の慣性モーメント

% 質量マトリクス %
Mdiag=[m1 m1 J1 m2 m2 J2];
M=diag(Mdiag);

Mr=inv(M);

%-------------
% 回転ばね

% ボディとグラウンド
i_spring=1;
krs(i_spring)=100;	%回転ばね1	
crs(i_spring)=10;	%回転ダンパ1
% kr(i_spring)=0;
% cr(i_spring)=0;
theta_s0(i_spring)=pi/3;	% ばね自然角度

theta_loc_s(i_spring)=0.0;		%	ボディ側 物体固定座標 ばね接続姿勢
theta_g(i_spring)	 =-pi/2;	%	グラウンド側 ばね接続姿勢

% ボディiとボディj

i_spring=2;
%krs(i_spring)=0;
%crs(i_spring)=0;
krs(i_spring)=500;	%回転ばね	
crs(i_spring)=10;	%回転ダンパ

theta_s0(i_spring)=pi/4;	% ばね自然角度

theta_loc_si(i_spring)=pi;	%	ボディi側 物体固定座標 ばね接続姿勢
theta_loc_sj(i_spring)=0.0;	%	ボディj側 物体固定座標 ばね接続姿勢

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
 
x0=[px(1) py(1) theta(1) px(2) py(2) theta(2) dx(1) dy(1) dtheta(1) dx(2) dy(2) dtheta(2)];

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;       % Integration start time
tf=9;       % Integration end time
step=0.04;  % Integration step
ndat=(1/step)*tf;


%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,x]=ode45(@sub_2pend_aug_func,[t0:step:tf],x0);

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)
    subplot(2,1,1)
    plot(t,x(:,3),'r-')
    %legend('\theta1')
    xlabel('time (s)')
    ylabel('\theta_1 (rad)')
    xlim([t0 tf])
    xticks([0:1:tf])
    ylim([-3 2])
    yticks([-3:1:2])
    grid on

    subplot(2,1,2)
    plot(t,x(:,6),'r-')
    %legend('\theta2')
    xlabel('time (s)')
    ylabel('\theta_2 (rad)')
    xlim([t0 tf])
    xticks([0:1:tf])
    ylim([-2 5])
    yticks([-2:1:5])
    grid on
   
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %
    fname=strcat('time_history.fig');    %図の名前の定義
    saveas(gcf,fname,'fig');            %gcf(現在表示された図)をファイル名fnameでfig形式で保存

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(2)

    writerObj = VideoWriter('pendulum_penalty.mp4', 'MPEG-4'); % ★MP4書き出し
    open(writerObj);    % ★for maing movie

for i=1:n

	% plot([始点x,終点x],[始点y,終点y])
	
	% 2重振り子
	b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
	b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

	b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
	b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	hold on
	plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], 'linewidth', 4); %線分のプロット

	% グラウンド固定のばね1接続部の描画
	i_spring=1;
	b1x=[0 0.3*l1*cos(theta_g(i_spring))];
	b1y=[0 0.3*l1*sin(theta_g(i_spring))];

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-k', 'linewidth', 2); %線分のプロット

	% 物体固定のばね1接続部の描画
	i_spring=1;
	b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)-l1*cos(x(i,3))+0.3*l1*cos(x(i,3)+theta_loc_s(i_spring))];
	b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)-l1*sin(x(i,3))+0.3*l1*sin(x(i,3)+theta_loc_s(i_spring))];

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-b', 'linewidth', 3); %線分のプロット

	% 回転ばね1の描画

	n_ds=5;

	spring_e=x(i,3)+theta_loc_s;
	spring_s=theta_g;
	d_spring=(spring_e-spring_s)/n_ds;

	for is=1:n_ds

		b1x=[0.2*l1*cos(spring_s+d_spring*(is-1)) 0.2*l1*cos(spring_s+d_spring*is)];
		b1y=[0.2*l1*sin(spring_s+d_spring*(is-1)) 0.2*l1*sin(spring_s+d_spring*is)];

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-r', 'linewidth', 4); %線分のプロット
	end


	% 物体i固定のばね2接続部の描画
	i_spring=2;
	b1x=[x(i,1)+l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))+0.3*l1*cos(x(i,3)+theta_loc_si(i_spring))];
	b1y=[x(i,2)+l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))+0.3*l1*sin(x(i,3)+theta_loc_si(i_spring))];

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-b', 'linewidth', 3); %線分のプロット

	% 物体j固定のばね2接続部の描画
	i_spring=2;
	b1x=[x(i,4)-l1*cos(x(i,6)) x(i,4)-l1*cos(x(i,6))+0.3*l1*cos(x(i,6)+theta_loc_sj(i_spring))];
	b1y=[x(i,5)-l1*sin(x(i,6)) x(i,5)-l1*sin(x(i,6))+0.3*l1*sin(x(i,6)+theta_loc_sj(i_spring))];

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-b', 'linewidth', 3); %線分のプロット

	% 回転ばね2の描画

	n_ds=5;

	spring_e=x(i,3)+theta_loc_si(i_spring);
	spring_s=x(i,6)+theta_loc_sj(i_spring);
	d_spring=(spring_e-spring_s)/n_ds;

	s0x=x(i,1)+l1*cos(x(i,3));
	s0y=x(i,2)+l1*sin(x(i,3));

	for is=1:n_ds

		b1x=[s0x+0.2*l1*cos(spring_s+d_spring*(is-1)) s0x+0.2*l1*cos(spring_s+d_spring*is)];
		b1y=[s0y+0.2*l1*sin(spring_s+d_spring*(is-1)) s0y+0.2*l1*sin(spring_s+d_spring*is)];

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-r', 'linewidth', 4); %線分のプロット
	end

	hold off

	axis([-4.5 4.5 -4.5 4.5],'square');    %座標軸の設定
	grid on; drawnow();
	%if ( i==0.1 ) sleep(1);   %初回は1秒待機
	%else sleep(0.01); endif  #この数値でアニメーション速度を調整

    frame = getframe;           % ★for maing movie
    writeVideo(writerObj,frame);% ★for maing movie

end

    close(writerObj);% ★for maing movie

%---------------------------------
% ９：解析結果のコマ送り描画

figure(3)

for i=1:10:n/2

	% plot([始点x,終点x],[始点y,終点y])
	
	% 2重振り子
	b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
	b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

	b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
	b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-b', 'linewidth', 4); %線分のプロット
	hold on
	plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], '-c', 'linewidth', 4); %線分のプロット

	% グラウンド固定のばね1接続部の描画
	i_spring=1;
	b1x=[0 0.3*l1*cos(theta_g(i_spring))];
	b1y=[0 0.3*l1*sin(theta_g(i_spring))];

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-k', 'linewidth', 2); %線分のプロット

	% 物体固定のばね1接続部の描画
	i_spring=1;
	b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)-l1*cos(x(i,3))+0.3*l1*cos(x(i,3)+theta_loc_s(i_spring))];
	b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)-l1*sin(x(i,3))+0.3*l1*sin(x(i,3)+theta_loc_s(i_spring))];

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-b', 'linewidth', 3); %線分のプロット

	% 回転ばね1の描画

	n_ds=5;

	spring_e=x(i,3)+theta_loc_s;
	spring_s=theta_g;
	d_spring=(spring_e-spring_s)/n_ds;

	for is=1:n_ds

		b1x=[0.2*l1*cos(spring_s+d_spring*(is-1)) 0.2*l1*cos(spring_s+d_spring*is)];
		b1y=[0.2*l1*sin(spring_s+d_spring*(is-1)) 0.2*l1*sin(spring_s+d_spring*is)];

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-r', 'linewidth', 4); %線分のプロット
	end


	% 物体i固定のばね2接続部の描画
	i_spring=2;
	b1x=[x(i,1)+l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))+0.3*l1*cos(x(i,3)+theta_loc_si(i_spring))];
	b1y=[x(i,2)+l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))+0.3*l1*sin(x(i,3)+theta_loc_si(i_spring))];

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-c', 'linewidth', 3); %線分のプロット

	% 物体j固定のばね2接続部の描画
	i_spring=2;
	b1x=[x(i,4)-l1*cos(x(i,6)) x(i,4)-l1*cos(x(i,6))+0.3*l1*cos(x(i,6)+theta_loc_sj(i_spring))];
	b1y=[x(i,5)-l1*sin(x(i,6)) x(i,5)-l1*sin(x(i,6))+0.3*l1*sin(x(i,6)+theta_loc_sj(i_spring))];

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-c', 'linewidth', 3); %線分のプロット

	% 回転ばね2の描画

	n_ds=5;

	spring_e=x(i,3)+theta_loc_si(i_spring);
	spring_s=x(i,6)+theta_loc_sj(i_spring);
	d_spring=(spring_e-spring_s)/n_ds;

	s0x=x(i,1)+l1*cos(x(i,3));
	s0y=x(i,2)+l1*sin(x(i,3));

	for is=1:n_ds

		b1x=[s0x+0.2*l1*cos(spring_s+d_spring*(is-1)) s0x+0.2*l1*cos(spring_s+d_spring*is)];
		b1y=[s0y+0.2*l1*sin(spring_s+d_spring*(is-1)) s0y+0.2*l1*sin(spring_s+d_spring*is)];

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-r', 'linewidth', 4); %線分のプロット
	end


	axis([-4.5 4.5 -4.5 4.5],'square');    %座標軸の設定
	grid on; drawnow();

end

	xlabel('x (m)')
	ylabel('y (m)')
    
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('doublependulum motion.fig');
    saveas(gcf,fname,'fig');
    
%---------------------------------
