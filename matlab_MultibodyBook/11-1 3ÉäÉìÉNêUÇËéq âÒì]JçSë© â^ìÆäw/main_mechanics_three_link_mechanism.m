% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l1 l2 l3 d om theta10 theta1amp


%---------------------------------
% ３：定数の定義
% definition of constant values

theta10=pi/2;        %theta1(運動指令)の初期値
theta1amp=pi/8;      %theta1(運動指令)の振幅

% body parameters
% 物体に関するパラメータ

l1=0.025*sqrt(5);   % body1の長さ/2
l2=0.15;            % body2の長さ/2
l3=0.075;           % body3の長さ/2
d=0.05;

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

theta(1)=theta10;
px(1)=l1*cos(theta(1));
py(1)=l1*sin(theta(1));

theta(2)=pi;
px(2)=-2*d;
py(2)=2*l1;

theta(3)=pi-acos(2/3);
px(3)=d+l3*cos(theta(3));
py(3)=l3*sin(theta(3));

q=[px(1) py(1) theta(1) px(2) py(2) theta(2) px(3) py(3) theta(3)];


%---------------------------------
% ５：運動学解析に関するパラメータの定義
% time parameters

% 配位変化

ncycle=3;              %運動の往復回数
tend=10;
om=ncycle/tend*(2*pi); %om= 2pi/T= 2pi/(tend/ncycle)= ncycle/tend*(2*pi)
t=[0:0.01:tend];
t=[0:0.001:tend];

%---------------------------------
% ６：運動学解析の実行
% mechanics

ndat=length(t);

for i=1:ndat


	[q,v,a]=sub_three_link_mechanism(q,t(i));   %q,v,aをsub_three_link_mechanism.mにより更新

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

    for i=1:6
	    subplot(3,3,i)
	    plot(tdat,qdat(:,i),'r-')
	    %xlabel('time (s)')
	    %ylabel(strcat('q(',num2str(i),')'))
	    grid on
    end
    for i=7:9
	    subplot(3,3,i)
	    plot(tdat,qdat(:,i),'r-')
	    xlabel('time (s)')
	    %ylabel(strcat('q(',num2str(i),')'))
	    grid on
    end

    subplot(3,3,1)
    title('x (m)')
    subplot(3,3,2)
    title('y (m)')
    subplot(3,3,3)
    title('\theta (rad)')
    subplot(3,3,1)
    ylabel('body 1')
    subplot(3,3,4)
    ylabel('body 2')
    subplot(3,3,7)
    ylabel('body 3')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %  
    fname=strcat('three_link_configration.fig');
    saveas(gcf,fname,'fig');

% 速度
figure(2)

    for i=1:6
	    subplot(3,3,i)
	    plot(tdat,vdat(:,i),'r-')
	    %xlabel('time (s)')
	    %ylabel(strcat('v(',num2str(i),')'))
	    grid on
    end

    for i=7:9
	    subplot(3,3,i)
	    plot(tdat,vdat(:,i),'r-')
	    xlabel('time (s)')
	    %ylabel(strcat('v(',num2str(i),')'))
	    grid on
    end

    subplot(3,3,1)
    title('dx/dt (m/s)')
    subplot(3,3,2)
    title('dy/dt (m/s)')
    subplot(3,3,3)
    title('d\theta/dt (rad/s)')
    subplot(3,3,1)
    ylabel('body 1')
    subplot(3,3,4)
    ylabel('body 2')
    subplot(3,3,7)
    ylabel('body 3')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('three_link_velocity.fig');
    saveas(gcf,fname,'fig');

% 加速度
figure(3)

    for i=1:6
	    subplot(3,3,i)
	    plot(tdat,adat(:,i),'r-')
	    %xlabel('time (s)')
	    %ylabel(strcat('a(',num2str(i),')'))
	    grid on
    end
    for i=7:9
	    subplot(3,3,i)
	    plot(tdat,adat(:,i),'r-')
	    xlabel('time (s)')
	    %ylabel(strcat('a(',num2str(i),')'))
	    grid on
    end    
    subplot(3,3,1)
    title('d^2 x/dt^2 (m/s^2)')
    subplot(3,3,2)
    title('d^2 y/dt^2 (m/s^2)')
    subplot(3,3,3)
    title('d^2 \theta/dt^2 (rad/s^2)')
    subplot(3,3,1)
    ylabel('body 1')
    subplot(3,3,4)
    ylabel('body 2')
    subplot(3,3,7)
    ylabel('body 3')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('three_link_acc.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

x=qdat;

n=length(t);

figure(4)
    writerObj = VideoWriter('three_link.mp4', 'MPEG-4'); % MP4書き出し
    open(writerObj);

	for i=1:30:n

		b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
		b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

		b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
		b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

		b3x=[x(i,7)-l3*cos(x(i,9)) x(i,7)+l3*cos(x(i,9))];
		b3y=[x(i,8)-l3*sin(x(i,9)) x(i,8)+l3*sin(x(i,9))];

		% plot([始点x,終点x],[始点y,終点y])

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
		hold on
		plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], 'linewidth', 4); %線分のプロット
		plot( [b3x(1),b3x(2)], [b3y(1),b3y(2)], 'linewidth', 4); %線分のプロット
		hold off

		axis([-0.3 0.3 -0.3 0.3]);
		grid on; drawnow();

		frame = getframe;           % ★for maing movie
		writeVideo(writerObj,frame);% ★for maing movie


		xlabel('{\bf X}')
		ylabel('{\bf Y}')
	end

    close(writerObj);% ★for maing movie

%---------------------------------
% ９：解析結果のコマ送り描画


figure(5)

	for i=1:200:fix(n/8)

		b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
		b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

		b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
		b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

		b3x=[x(i,7)-l3*cos(x(i,9)) x(i,7)+l3*cos(x(i,9))];
		b3y=[x(i,8)-l3*sin(x(i,9)) x(i,8)+l3*sin(x(i,9))];

		% plot([始点x,終点x],[始点y,終点y])

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'b','linewidth', 4); %線分のプロット
		hold on
		plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], 'r','linewidth', 4); %線分のプロット
		plot( [b3x(1),b3x(2)], [b3y(1),b3y(2)], 'k','linewidth', 4); %線分のプロット

		axis([-0.3 0.3 -0.3 0.3]);
		grid on;

	% 	xlabel('{\bf X}')
	% 	ylabel('{\bf Y}')
	end

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('three_link_motion.fig');    %図の名前の定義
    saveas(gcf,fname,'fig');         %gcf(現在表示された図)をファイル名fnameでfig形式で保存
%% 

figure(6)

	for i=1:800:2401

		b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
		b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

		b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
		b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

		b3x=[x(i,7)-l3*cos(x(i,9)) x(i,7)+l3*cos(x(i,9))];
		b3y=[x(i,8)-l3*sin(x(i,9)) x(i,8)+l3*sin(x(i,9))];

		% plot([始点x,終点x],[始点y,終点y])

		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
		hold on
		plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], 'linewidth', 4); %線分のプロット
		plot( [b3x(1),b3x(2)], [b3y(1),b3y(2)], 'linewidth', 4); %線分のプロット
	    hold off

		axis([-0.3 0.1 -0.1 0.3]);
		grid on;
	    xticks(-0.3:0.1:0.3)
	    yticks(-0.3:0.1:0.3)

		xlabel('x(m)')
		ylabel('y(m)')    

	    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 18) 
	    fname=strcat('three_link_motion_i',num2str(i));    %図の名前の定義
	    saveas(gcf,fname,'fig');            %gcf(現在表示された図)をファイル名fnameでfig形式で保存

	end

%---------------------------------

