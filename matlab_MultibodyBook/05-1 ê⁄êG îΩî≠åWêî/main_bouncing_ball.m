% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ２：グローバル変数の定義（関数プログラムとの数値の受け渡し）

global res Mr Q

%---------------------------------
% ３：定数の定義
% definition of constant values

m=5;        
g=9.81;     %重力加速度
res=0.8;		%反発係数

% 質量マトリクス %
M=[m 0;
   0 m];

Mr=inv(M);
% 外力マトリクス %
Q=[0 -m*g]';

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

x0=0;
y0=1;
dx0=0.1;
dy0=0.1;

y0=[x0 y0 dx0 dy0];

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

t0=0;       %% 積分時間 %%
tf=4;
step=0.01;   %% 積分ステップ間隔 %%
ndat=(1/step)*tf;

%---------------------------------
% ６：数値シミュレーションの実行
% numerical integration

% ode45の説明
% [t,y]=ode45('１階の運動方程式を示す関数名',[開始時刻:時間増分:終了時刻],初期条件)
% 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

t_total = [];
y_total = [];
tspan = [t0 tf];

while tspan(1) < tspan(2)
    options = odeset('Events', @hit_ground);
    %[t, x, te, xe, ie] = ode45(@myODE, tspan, x0, options);
    [t, y, te, ye, ie] = ode45(@sub_bouncing_ball, [tspan(1):step:tspan(2)], y0, options);
    disp(t(:))
    % 結果の蓄積
    t_total = [t_total; t];
    y_total = [y_total; y];

    if isempty(te)
        break; % イベントがなければ終了
    end

    % 修正して再スタート
    y0 = [ye(1) -res *ye(2) ye(3) -res * ye(4)];
    tspan(1) = te;

end

clear t;
clear y;

t = t_total;
y = y_total;

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

figure(1)
subplot(4,1,1)
plot(t,y(:,1),'r-')
legend('x')
xlabel('time(sec)')
ylabel('x(m)')
grid on

subplot(4,1,2)
plot(t,y(:,2),'r-')
legend('y')
xlabel('time(sec)')
ylabel('y(m)')
grid on

subplot(4,1,3)
plot(t,y(:,3),'r-')
legend('y')
xlabel('time(sec)')
ylabel('dx(m/s)')
grid on

subplot(4,1,4)
plot(t,y(:,4),'r-')
legend('y')
xlabel('time(sec)')
ylabel('dy(m/s)')
grid on

fname=strcat('bouncing_ball.fig');
saveas(gcf,fname,'fig');

%---------------------------------
% ８：解析結果のアニメーション描画
% Animation

n=length(t)

figure(3)
%for i=1:n  %簡易アニメーション
for i=1:length(y(:,1))  %簡易アニメーション    

% plot([始点x,終点x],[始点y,終点y])

 plot( y(i,1),y(i,2), 'ro'); 
 axis([-2,2,-2,2],'square');    %座標軸の設定
 grid on; drawnow();
 %if ( i==0.1 ) sleep(1);   %初回は1秒待機
 %else sleep(0.01); endif  %この数値でアニメーション速度を調整
 
end
%---------------------------------
