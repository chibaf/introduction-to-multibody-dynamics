% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l1 l2 Mr m1 m2 g kts cts lts0

%---------------------------------
% ３：定数の定義
% definition of constant values

% body parameters
% 物体に関するパラメータ

m1=5;			%振子1の質量
m2=5;			%振子2の質量

l1=1;			%振子1の長さ/2
l2=1;			%振子2の長さ/2

J1=m1*(2*l1)^2/12;	%振子1の慣性モーメント
J2=m2*(2*l2)^2/12;	%振子2の慣性モーメント

g=9.81;     %重力加速度

lts0=0.1;
kts=100;
cts=10;
 
% 質量マトリクス %
Mdiag=[m1 m1 J1 m2 m2 J2];
M=diag(Mdiag);

Mr=inv(M);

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
py(2)=2*l1*sin(theta(1))+l2*sin(theta(2)); %ばねが縮み，2つのbodyのばねの接続点が重なった状態

dtheta(2)=0;
dx(2)=0;
dy(2)=0;
 
x0=[px(1) py(1) theta(1) px(2) py(2) theta(2) dx(1) dy(1) dtheta(1) dx(2) dy(2) dtheta(2)];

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

[t,x]=ode45(@sub_pend_spring_body_aug_func,[t0:step:tf],x0);

for i = 1:length(t)  % subプログラム内で計算した拘束力の呼び出し
    [~,Qc(i,:)] = sub_pend_spring_body_aug_func(t(i),x(i,:));
end

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)
    subplot(2,1,1)
    plot(t,x(:,3),'r-')
    %legend('\theta1')
    %xlabel('time (s)') 
    ylabel('\theta_1 (rad)')    
    grid on
    ylim([-3 2])
    yticks(-3:1:2)

    subplot(2,1,2)
    plot(t,x(:,6),'r-')
    %legend('\theta2')
    xlabel('time (s)')
    ylabel('\theta_2 (rad)')  
    grid on
    ylim([-6 4])

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('time_history.fig');
    saveas(gcf,fname,'fig');


% 回転ジョイント部の拘束力        ジョイント部の拘束力を計算

for i=1:length(t)

    xC=-l1*cos(x(i,3));  %  　重心から端点までのベクトル
    yC=-l1*sin(x(i,3));  %  　重心から端点までのベクトル

    nC(i,1)=xC*Qc(i,2)-yC*Qc(i,1);%  　拘束力による重心回りのモーメント
    
end

    Fc=[Qc(:,1) Qc(:,2) Qc(:,3)-nC(:,1)];%  　回転ジョイント部の拘束力

figure(4)
    subplot(3,1,1)
	plot(t,Fc(:,1),'r-')
	%xlabel('time (s)')
	ylabel('Fcx (N)')
	%legend('Fcx1')
	grid on

	subplot(3,1,2)
	plot(t,Fc(:,2),'r-')
	%xlabel('time (s)')
	ylabel('Fcy (N)')
	%legend('Fcy1')
	grid on

	subplot(3,1,3)
	plot(t,Fc(:,3),'r-')
	xlabel('time (s)')
	ylabel('Fcn (Nm)')
	%legend('Fcn1')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 12) 
    fname=strcat('constraint_force1.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(2)

    writerObj = VideoWriter('pendulum_penalty.mp4', 'MPEG-4'); % ★MP4書き出し
    open(writerObj);    % ★for maing movie

for i=1:n 

	% plot([始点x,終点x],[始点y,終点y])

	b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
	b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];
	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	hold on

	b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
	b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];
	plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], 'linewidth', 4); %線分のプロット

	plot( [b1x(2),b2x(1)], [b1y(2),b2y(1)], '-r', 'linewidth', 2); %線分のプロット


	hold off

	axis([-5 5 -5 5],'square');    %座標軸の設定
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
	for i=1:30:n  %簡易アニメーション    

	% plot([始点x,終点x],[始点y,終点y])

		b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
		b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];
		plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], '-b', 'linewidth', 4); %線分のプロット
		hold on

		b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
		b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];
		plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], '-c', 'linewidth', 4); %線分のプロット

		plot( [b1x(2),b2x(1)], [b1y(2),b2y(1)], '-r', 'linewidth', 2); %線分のプロット

		axis([-5 5 -5 5],'square');    %座標軸の設定
        xticks(-5:2.5:5)
        yticks(-5:2.5:5)
        grid on; drawnow();	 
	end

	xlabel('x (m)')
	ylabel('y (m)')

	set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
	fname=strcat('planar motion.fig');
	saveas(gcf,fname,'fig');


%------------------------------------------------------------

