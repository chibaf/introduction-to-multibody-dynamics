% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


%---------------------------------
% １：ワークスペースの初期化，図の初期化


clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global kc cc Mr Q

%---------------------------------
% ３：定数の定義
% definition of constant values

% body parameters
% 物体に関するパラメータ

m=1;

Mr=1/m;  %1次元ではinv(M)=1/m

% external force vector
% 外力マトリックス

Q=0;     %弾性接触力以外の外力0

% parameters of contact force model
% 弾性力モデルのパラメータ(Kelvin Voigtモデル)

kc=1e3;		% spring coefficient
cc=10;     % damping coefficient

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

px0	=-0.1;
dx0	=0.2;

y0=[px0;dx0];


%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;	     % Integration start time
tf=1;		 % Integration end time
step=0.0001; % Integration step
ndat=(1/step)*tf;


%---------------------------------
% ６-１：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

[t,y]=ode45(@sub_linear_contact_force_K_V,[t0:step:tf],y0);

for i = 1:length(t)  %subプログラム内で計算した弾性力の呼び出し
    [~,Fcont(i,:)] = sub_linear_contact_force_K_V(t(i),y(i,:));
end

%---------------------------------
% ６-２：数値シミュレーションの実行
% numerical integration

% 弾性力モデルのパラメータ
% 散逸なし(フックの法則)の場合

kc=1e3;		% spring coefficient
cc=0;     % damping coefficient, フックの法則では0

% numerical integration
% 数値積分

[t,y_c0]=ode45(@sub_linear_contact_force_K_V,[t0:step:tf],y0);

for i = 1:length(t)  %subプログラム内で計算した弾性力の呼び出し
    [~,Fcont_c0(i,:)] = sub_linear_contact_force_K_V(t(i),y_c0(i,:));
end

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)
	subplot(3,1,1)
	plot(t,y(:,1),'r-')      %Kelvin Voigtモデルでの解析結果を赤線でプロット
	hold on
	plot(t,y_c0(:,1),'b-')   %フックの法則での解析結果を青線でプロット
	%legend('x')
	xlabel('time (s)')
	ylabel('x (m)')
	grid on

	subplot(3,1,2)
	plot(t,y(:,2),'r-')
	hold on
	plot(t,y_c0(:,2),'b-')
	%legend('v')
	xlabel('time (s)')
	ylabel('v (m/s)')
	grid on

	subplot(3,1,3)
	plot(t,Fcont(:),'r-')
	hold on
	plot(t,Fcont_c0(:),'b-')
	%legend('contact force')
	xlabel('time (s)')
	ylabel('Contact force (N)')
    grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('contact_force.fig');
    saveas(gcf,fname,'fig');


figure(2)
	plot(y(:,1),-Fcont(:),'r-')
	hold on
	plot(y_c0(:,1),-Fcont_c0(:),'b-')

    xlabel('displacement \delta (m)')
	ylabel('Contact force -F_{contact} (N)')
    xlim([-0.01 0.01]);
    grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('contact_force vs x.fig');
    saveas(gcf,fname,'fig');


figure(3)
	plot(y(:,1),y(:,2),'r-')
	hold on
	plot(y_c0(:,1),y_c0(:,2),'b-')

	xlabel('displacement x (m)')
	ylabel('velocity v (m/s)')
    xlim([-0.01 0.01]);
    grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('v vs x.fig');
    saveas(gcf,fname,'fig');


figure(4)
	plot(y(:,1),-Fcont(:),'r-')
	hold on
	
    xlabel('displacement \delta (m)')
    ylabel('Contact force -F_{contact} (N)')
    xlim([-0.01 0.01]);
    ylim([-2 6]);
    grid on

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14)    
    fname=strcat('contact_force vs x2.fig');
    saveas(gcf,fname,'fig');

%---------------------------------
