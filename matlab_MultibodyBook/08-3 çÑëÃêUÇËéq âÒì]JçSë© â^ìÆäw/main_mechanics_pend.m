% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l theta10 theta1amp om

%---------------------------------
% ３：定数の定義
% definition of constant values

nbody=1;
n=3*nbody;


l=1;        %振子の長さ/2

theta10=-pi/2;
theta1amp=pi/3;


%---------------------------------
% ４：初期条件（初期位置）の定義
% initial condition(initial position and initial velocity)

theta(1)=theta10;
px(1)=l*cos(theta(1));
py(1)=l*sin(theta(1));

q=[px(1) py(1) theta(1)];

%---------------------------------
% ５：運動学解析に関するパラメータの定義
% time parameters

% 配位変化

ncycle=3;
tend=10;
om=ncycle/tend*(2*pi);
t=[0:0.01:tend];

%---------------------------------
% ６：運動学解析の実行
% mechanics

ndat=length(t);

for i=1:ndat

	qinput(i)=theta10+theta1amp*sin(om*t(i));
	vinput(i)= theta1amp*om*cos(om*t(i));
	ainput(i)=-theta1amp*om^2*sin(om*t(i));

	[q,v,a]=sub_mechanics_pend(q,t(i));

	tdat(i)=t(i);
	qdat(i,:)=q;
	vdat(i,:)=v;
	adat(i,:)=a;

end

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

% 配位
figure(1)

    for i=1:n
	    subplot(nbody,3,i)
	    plot(tdat,qdat(:,i),'r-')
	    xlabel('time (s)')
	    ylabel(strcat('q(',num2str(i),')'))
	    grid on

    end

    subplot(nbody,3,1)
    title('x (m)')
    subplot(nbody,3,2)
    title('y (m)')
    subplot(nbody,3,3)
    title('\theta (rad)')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 12) 
    fname=strcat('pend_configration.fig');
    saveas(gcf,fname,'fig');


% 速度
figure(2)

    for i=1:n
	    subplot(nbody,3,i)
	    plot(tdat,vdat(:,i),'r-')
	    xlabel('time (s)')
	    ylabel(strcat('v(',num2str(i),')'))
	    grid on
    end

    subplot(nbody,3,1)
    title('dx/dt (m/s)')
    subplot(nbody,3,2)
    title('dy/dt (m/s)')
    subplot(nbody,3,3)
    title('d\theta/dt (rad/s)')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 12) 
    fname=strcat('pend_velocity.fig');
    saveas(gcf,fname,'fig');


% 加速度
figure(3)

    for i=1:n
	    subplot(nbody,3,i)
	    plot(tdat,adat(:,i),'r-')
	    xlabel('time (s)')
	    ylabel(strcat('a(',num2str(i),')'))
	    grid on
    end

    subplot(nbody,3,1)
    title('d^2 x/dt^2 (m/s^2)')
    subplot(nbody,3,2)
    title('d^2 y/dt^2 (m/s^2)')
    subplot(nbody,3,3)
    title('d^2 \theta/dt^2 (rad/s^2)')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 12) 
    fname=strcat('pend_acc.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(100)
	writerObj = VideoWriter('pendulum_mechanics.mp4', 'MPEG-4'); % MP4書き出し
	open(writerObj);

	for i=1:10:n  %簡易アニメーション
		b1x=[qdat(i,1)-l*cos(qdat(i,3)) qdat(i,1)+l*cos(qdat(i,3))];
		b1y=[qdat(i,2)-l*sin(qdat(i,3)) qdat(i,2)+l*sin(qdat(i,3))];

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
