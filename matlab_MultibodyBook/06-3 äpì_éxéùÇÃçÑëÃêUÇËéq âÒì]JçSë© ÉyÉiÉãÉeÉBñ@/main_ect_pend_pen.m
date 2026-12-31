% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l l2 Mr Q kC

%---------------------------------
% ３：定数の定義
% definition of constant values

g=9.81;     %重力加速度

% body parameters
% 物体に関するパラメータ

m=5;        %振子の質量
l=sqrt(3);  %振子の長さ
l2 = 1;     %振子対角線の長さの半分
J=m*l^2/9;  %慣性モーメント

% stiffness coefficient for penalty method
% ペナルティ法の剛性係数

kC=1e6;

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
px(1)=l2*cos(theta(1));
py(1)=l2*sin(theta(1));
dtheta(1)=0;
dx(1)=-3.5;
dy(1)=-3.5;

phi2 = pi/3;  %振子対角線の交わる角度

y0=[px(1) py(1) theta(1) dx(1) dy(1) dtheta(1)];

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;		% Integration start time
tf=10;		% Integration end time
step=0.04;	% Integration step
ndat=(1/step)*tf;

%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,y]=ode45(@sub_rect_pend_pen,[t0:step:tf],y0);

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)
	subplot(3,1,1)
	plot(t,y(:,1),'r-')
	%legend('x')
	%xlabel('time (s)')
	ylabel('x (m)') 
	grid on
    yticks([-1:0.5:1])

	subplot(3,1,2)
	plot(t,y(:,2),'r-')
	%legend('y')
	%xlabel('time (s)')
	ylabel('y (m)') 
	grid on
    ylim([-1 0.5])

	subplot(3,1,3)
	plot(t,y(:,3),'r-')
	%legend('\theta')
	xlabel('time (s)')
	ylabel('\theta (rad)') 
	grid on
    ylim([-4 1])
    yticks([-4:1:1])

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('time_history.fig');
    saveas(gcf,fname,'fig');


%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(2)

	writerObj = VideoWriter('rect_pend.mp4', 'MPEG-4'); % ★MP4書き出し
	open(writerObj);    % ★for maing movie

	for i=1:100  %簡易アニメーション    
		b1x=[y(i,1)-l2*cos(y(i,3)) y(i,1)+l2*cos(y(i,3)+phi2) y(i,1)+l2*cos(y(i,3)) y(i,1)-l2*cos(y(i,3)+phi2)];
		b1y=[y(i,2)-l2*sin(y(i,3)) y(i,2)+l2*sin(y(i,3)+phi2) y(i,2)+l2*sin(y(i,3)) y(i,2)-l2*sin(y(i,3)+phi2)];
		rectx = [b1x b1x(1)];
		recty = [b1y b1y(1)];


		% plot([始点x,終点x],[始点y,終点y])
        plot(y(i,1),y(i,2),'Marker','o')
        hold on
		plot( rectx, recty, 'linewidth', 4); %線分のプロット
        hold off
		axis([-3,3,-3,3],'square');    %座標軸の設定
		grid on; drawnow();
		%axis equal;
		%if ( i==0.1 ) sleep(1);   %初回は1秒待機
		%else sleep(0.01); endif  %この数値でアニメーション速度を調整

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

for i=1:30:n 
		b1x=[y(i,1)-l2*cos(y(i,3)) y(i,1)+l2*cos(y(i,3)+phi2) y(i,1)+l2*cos(y(i,3)) y(i,1)-l2*cos(y(i,3)+phi2)];
		b1y=[y(i,2)-l2*sin(y(i,3)) y(i,2)+l2*sin(y(i,3)+phi2) y(i,2)+l2*sin(y(i,3)) y(i,2)-l2*sin(y(i,3)+phi2)];
		rectx = [b1x b1x(1)];
		recty = [b1y b1y(1)];


		% plot([始点x,終点x],[始点y,終点y])
        plot(y(i,1),y(i,2),'Marker','o')
        hold on
		plot( rectx, recty, 'linewidth', 4); %線分のプロット
		axis([-3,3,-3,3],'square');    %座標軸の設定
		grid on; 
    
end

	xlabel('x (m)')
	ylabel('y (m)')
	
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('rect_pend.fig');  
    saveas(gcf,fname,'fig');
%---------------------------------
