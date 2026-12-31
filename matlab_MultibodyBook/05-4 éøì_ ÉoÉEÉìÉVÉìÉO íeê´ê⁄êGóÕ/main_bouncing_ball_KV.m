% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global kc cc Mr Fg

%---------------------------------
% ３：定数の定義
% definition of constant values

g=9.81;     %重力加速度

% body parameters
% 物体に関するパラメータ

m=5;
        
% parameters of contact force model
% 弾性力モデルのパラメータ

kc=1e7;		% spring coefficient
cc=500;     % damping coefficient

% mass matrix 
% 質量マトリックス

M=diag([m m]);  %[m 0;0 m]と同じ
Mr=inv(M);      %Mの逆行列

% external force vector
% 外力マトリックス

Fg=[0 -m*g]';

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

px0	=0;
py0	=1;
dx0	=0.2;
dy0	=0.1;

y0=[px0 py0 dx0 dy0];     %状態変数ベクトルの初期値

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;		% Integration start time
tf=5;		% Integration end time
step=0.01;	% Integration step
ndat=(1/step)*tf;

%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される


% [t,y]=ode45('dyを返す関数名',設定時間,初期条件)により時間ベクトルtと積分結果yが出力される
[t,y]=ode45(@sub_bouncing_ball_KV,[t0:step:tf],y0);

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history


figure(1)
	subplot(4,1,1)        %4行1列の図の1枚目
	plot(t,y(:,1),'r-')   %状態変数yの第1列要素,すなわち変位xをtに対してプロット
	%legend('x')           %凡例
	%xlabel('time (s)')
	ylabel('x (m)')
	grid on

	subplot(4,1,2)
	plot(t,y(:,2),'r-')
	%legend('y')
	%xlabel('time (s)')
	ylabel('y (m)')
	grid on

	subplot(4,1,3)
	plot(t,y(:,3),'r-')
	%legend('y')
	%xlabel('time (s)')
	ylabel('v_x (m/s)')
	ylim([-1 1])
	grid on

	subplot(4,1,4)
	plot(t,y(:,4),'r-')
	%legend('y')
	xlabel('time (s)')
	ylabel('v_y (m/s)')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('time_history.fig');    %図の名前の定義
    saveas(gcf,fname,'fig');            %gcf(現在表示された図)をファイル名fnameでfig形式で保存


figure(2)
	plot(y(:,1),y(:,2),'r-')
    hold on
	grid on
	range=1;
    plot([-range range],[0.0 0.0],'b');            %ground
	axis([-range,range,-range,range],'square');    %座標軸の設定
	%legend('x-y')
	xlabel('x (m)')
	ylabel('y (m)')
 
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('bouncing_ball.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(3)

	writerObj = VideoWriter('bouncing_ball.mp4', 'MPEG-4'); % ★MP4書き出し
	open(writerObj);    % ★for making movie
    
    plot([-range range],[0.0 0.0],'b'); %ground
    hold on
   
	for i=1:3:n  %簡易アニメーション    

	    % plot([始点x,終点x],[始点y,終点y])
        
	    plot( y(i,1),y(i,2), 'ro');
	    axis([-range,range,-range,range],'square');    %座標軸の設定
	    grid on; drawnow();
	    %if ( i==0.1 ) sleep(1);   %初回は1秒待機
	    %else sleep(0.01); endif  %この数値でアニメーション速度を調整

	    frame = getframe;           % for making movie
	    writeVideo(writerObj,frame);% for making movie

    end

	xlabel('x (m)')
	ylabel('y (m)')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %  

	close(writerObj);% for making movie

%---------------------------------
