% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global l1 l2 Mr m1 m2 g km cm om B A err_i_1 err_i_2 im

%---------------------------------
% ３：定数の定義
% definition of constant values

% body parameters
% 物体に関するパラメータ

m1=1;%振子1の質量
m2=1;%振子2の質量
l1=1;%振子1の長さ/2
l2=1.6;%振子2の長さ/2
J1=m1*(2*l1)^2/12;  %振子1の慣性モーメント
J2=m2*(2*l2)^2/12;  %振子2の慣性モーメント
g=9.81;     %重力加速度
err_i_1 = 0;
err_i_2 = 0;
km = 320000;  % Kp
cm = 7000;    % Kd
im = 320;   % Ki
om = 1;
%om = 1;
A = 2*pi;
B = 1;
 
% mass matrix 
% 質量マトリクス 

Mdiag=[m1 m1 J1 m2 m2 J2];
M=diag(Mdiag);

Mr=inv(M);

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

theta(1)=30*pi/180;
px(1)=l1*cos(theta(1));
py(1)=l1*sin(theta(1));

dtheta(1)=0;
dx(1)=0;
dy(1)=0;

theta(2)=0;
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
tf=6;       % Integration end time
step=0.01;  % Integration step
ndat=(1/step)*tf;

%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,x]=ode45(@sub_two_link_robot_arm_aug_func,[t0:step:tf],x0);

for i = 1:length(t)  % subプログラム内で計算した拘束力の呼び出し
    [~,Qc(i,:)] = sub_two_link_robot_arm_aug_func(t(i),x(i,:));
end

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

theta_r1 = 30*pi/180 + A*sin(om*t);
theta_r2 = asin( (B-2*l1*sin(theta_r1)) / (2*l2) );
tip_ry = 2*l1*sin(theta_r1)+2*l2*sin(theta_r2);
tip_rx = 2*l1*cos(theta_r1)+2*l2*cos(theta_r2);
tipx = 2*l1*cos(x(:,3))+2*l2*cos(x(:,6));
tipy = 2*l1*sin(x(:,3))+2*l2*sin(x(:,6));

% time history
% 時刻歴

figure(1)
    subplot(4,1,1)
    plot(t,x(:,3),'r-')
    legend('\theta1')
    xlabel('time (sec)')
    ylabel('\theta1 (rad)')
    grid on
    
    subplot(4,1,2)
    plot(t,x(:,6),'r-')
    legend('\theta2')
    xlabel('time (sec)')
    ylabel('\theta2 (rad)')
    grid on
    
    subplot(4,1,3)
    plot(t,theta_r1-x(:,3),'r-')
    legend('err_{\theta1}')
    xlabel('time (sec)')
    ylabel('\theta2 (rad)')
    grid on
    subplot(4,1,4)
    plot(t,theta_r2-x(:,6),'r-')
    legend('err_{\theta2}')
    xlabel('time (sec)')
    ylabel('\theta2 (rad)')
    grid on
    
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 11) %
    fname=strcat('Tip_1_om2.fig');
    saveas(gcf,fname,'fig');


figure(2)
    subplot(2,1,1)
    plot(t,tip_ry,'r-')
    hold on
    plot(t,tipy,'b-')
    hold off
    legend('Tip_{yref}','Tip_y')
    xlabel('time (sec)')
    ylabel('Tip y (m)')
    ylim([0 2])
    grid on
    
    subplot(2,1,2)
    plot(t,tip_rx,'r-')
    hold on
    plot(t,tipx,'b-')
    hold off
    legend('Tip_{xref}','Tip_x')
    xlabel('time (sec)')
    ylabel('Tip x (m)')
    grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %
    fname=strcat('Tip_2_om2.fig');
    saveas(gcf,fname,'fig');

% 拘束力      ジョイント部の拘束力を計算

	for i=1:length(t)

		xC10=-l1*cos(x(i,3));  %　ボディ1重心からジョイント点A1までのベクトル
		yC10=-l1*sin(x(i,3));   %　ボディ1重心からジョイント点A1までのベクトル

		xC12=l1*cos(x(i,3));  %　ボディ1重心からジョイント点B1までのベクトル
		yC12=l1*sin(x(i,3));   %　ボディ1重心からジョイント点B1までのベクトル

		xC21=-l2*cos(x(i,6));  %　ボディ2重心からジョイント点A2までのベクトル
		yC21=-l2*sin(x(i,6));   %　ボディ2重心からジョイント点A2までのベクトル

		nC21(i,1)=xC21*Qc(i,5)-yC21*Qc(i,4);%

		nC12(i,1)=xC12*(-Qc(i,5))-yC12*(-Qc(i,4));%

		nC10(i,1)=xC10*(Qc(i,2)+Qc(i,5))-yC10*(Qc(i,1)+Qc(i,4));%

	end

    Fc2=[Qc(:,4) Qc(:,5) Qc(:,6)-nC21(:,1)];  %　回転ジョイント部の拘束力  
    Fc1=[Qc(:,1)+Qc(:,4) Qc(:,2)+Qc(:,5) Qc(:,3)-nC10(:,1)-nC12(:,1)-Fc2(:,3)];   %　回転ジョイント部の拘束力

figure(5)
    subplot(3,1,1)
	plot(t,Fc1(:,1),'r-')
	xlabel('time (sec)')
	ylabel('Fcx (N)')
    legend('Fcx1')
	grid on

	subplot(3,1,2)
	plot(t,Fc1(:,2),'r-')
	xlabel('time (sec)')
	ylabel('Fcy (N)')
    legend('Fcy1')
	grid on

	subplot(3,1,3)
	plot(t,Fc1(:,3),'r-')
	xlabel('time (sec)')
	ylabel('Fcn (Nm)')
    legend('Fcn1')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 12) 
    fname=strcat('constraint_force1.fig');
    saveas(gcf,fname,'fig');

figure(6)
    subplot(3,1,1)
	plot(t,Fc2(:,1),'r-')
	xlabel('time (sec)')
	ylabel('Fcx (N)')
    legend('Fcx2')
	grid on

	subplot(3,1,2)
	plot(t,Fc2(:,2),'r-')
	xlabel('time (sec)')
	ylabel('Fcy (N)')
    legend('Fcy2')
	grid on

	subplot(3,1,3)
	plot(t,Fc2(:,3),'r-')
	xlabel('time (sec)')
	ylabel('Fcn (Nm)')
    legend('Fcn2')
	grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 12) 
    fname=strcat('constraint_force2.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t);

figure(3)

    writerObj = VideoWriter('Tip_om2.mp4', 'MPEG-4'); % ★MP4書き出し
    open(writerObj);    % ★for maing movie

for i=1:10:n  %簡易アニメーション
	b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
	b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

	b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
	b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

	% plot([始点x,終点x],[始点y,終点y])

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)], 'linewidth', 4); %線分のプロット
	hold on
	plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)], 'linewidth', 4); %線分のプロット
	hold off

	axis([-6 6 -6 6],'square');    %座標軸の設定
	grid on; drawnow();
	%if ( i==0.1 ) sleep(1);   %初回は1秒待機
	%else sleep(0.01); endif  #この数値でアニメーション速度を調整

    frame = getframe;           % ★for maing movie
    writeVideo(writerObj,frame);% ★for maing movie

end

    close(writerObj);% ★for maing movie

%---------------------------------
% ９：解析結果のコマ送り描画

figure(4)

for i=1:15:121  %コマ送り
	b1x=[x(i,1)-l1*cos(x(i,3)) x(i,1)+l1*cos(x(i,3))];
	b1y=[x(i,2)-l1*sin(x(i,3)) x(i,2)+l1*sin(x(i,3))];

	b2x=[x(i,4)-l2*cos(x(i,6)) x(i,4)+l2*cos(x(i,6))];
	b2y=[x(i,5)-l2*sin(x(i,6)) x(i,5)+l2*sin(x(i,6))];

	% plot([始点x,終点x],[始点y,終点y])

	plot( [b1x(1),b1x(2)], [b1y(1),b1y(2)],'b', 'linewidth', 4); %線分のプロット
	hold on
	plot( [b2x(1),b2x(2)], [b2y(1),b2y(2)],'r', 'linewidth', 4); %線分のプロット

	axis([-4 8 -6 6],'square');    %座標軸の設定
	grid on;

end
    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) %
    fname=strcat('Tip_om2.fig');
    saveas(gcf,fname,'fig')

%----------------------------------------------------------------------
