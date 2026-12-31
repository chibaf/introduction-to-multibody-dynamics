% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
clc
close all

%---------------------------------
% ２：システムの設定

%状態変数x = [y;yd] (x(1)=y, x(2)=yd)
%運動方程式 m*ydd=-m*gよりydd=-g
%状態方程式 [yd;ydd]=[0,1;0,0]*[y;yd]+[0;-g]*1 (xd=A*x+b*u)
%システム行列

A = [0,1; 0,0];
b = [0; -9.81];
u = 1;

%% 線形システム
i_ball_pend = @(t,x) A * x + b * u; %@(t,x)はtとxの関数であることを表す

%---------------------------------
% ５：数値シミュレーションの時間に関するパラメータの定義
% time parameters

tspan = [0, 5];                     %開始時刻と終了時刻

%---------------------------------
% ４：初期条件（初期位置，初期速度）の定義
% initial condition(initial position and initial velocity)

%% イベント検出を用いた求解
% 初期パラメータ 詳しくは後述する

ini = [1, 1];                       %yとydの初期値

tout = tspan(1); 
xout = ini;
teout = [];
xeout = [];
ieout = [];

%---------------------------------
% ６-１：数値シミュレーションの実行
% numerical integration

options = odeset('Events',@events,'OutputFcn',@odeplot,'OutputSel',1);
% イベント検出及びx(1)をプロットするためのセットアップ

fig = figure;
ax = axes;
ax.XLim = [0 4];
ax.YLim = [0 1.5];
hold on
box on

% 初めに大きな直交座標系を作成しその後にグラフを一部分ずつ張り付けていく

for i = 1:10
   [t,x,te,xe,ie] = ode45(i_ball_pend,tspan,ini,options);
   % x(1) = y = 0 でodeの積分処理が停止し，その点までグラフが描かれ，停止した点のtとxの値を
   % te,xeにそれぞれ格納する．そして下記の処理が実行される．
   
   nt = length(t);
   tout = [tout; t(2:nt)];
   xout = [xout; x(2:nt,:)];
   % 初期値の次から値を連結していく。最終的に完成するグラフ全体のtとxになる。
   
   teout = [teout; te];          
   xeout = [xeout; xe];
   ieout = [ieout; ie];
   % 停止した点のtとxの値を連結していく。
   
   e=0.8;
   ini(1) = 0;
   ini(2) = -e*x(nt,2);
   % 初期値を更新する．今x(1) = y = 0 でodeの積分処理を停止したため，ballは地面にある．
   % そのため次回の積分の初期値をini(1)=y=0,ini(2)=yd=-e*x(nt,2)(跳ね返るballの速度)としている．
   % これにより次回のodeの積分は地面から跳ね返った直後の状態から開始されることになる．
   % そして再び地面につく(x(1)=0)まで状態方程式i_ball_pendが積分され，yが逐次得られる．
   % ボールが跳ね返る瞬間の速度をe倍しているためエネルギーは保存されている
   % ことを踏まえると、初速度は 20*e*e*...　と繰り返すたび減少していく
   
   tspan(1) = t(nt);
   % 次の区間の初めを、今回の終了した時間にする。
   
end 

%---------------------------------
% ７：解析結果の時刻歴と軌道の描画
% time history

    plot(teout,xeout(:,1),'ro')
    % x(1) = 0 に赤い丸をつける。

    xlabel('time (s)');   
    ylabel('y(m)'); 
    grid on
    %title('Ball trajectory and the events');
    hold off

    set(0,'ShowHiddenHandles','on')       %figure内のUI Controlを非表示に設定
    h_uico=(findobj('type','uicontrol'));
    set(h_uico,'visible','off');

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 14) 
    fname=strcat('bouncingball.fig');    %図の名前の定義
    saveas(gcf,fname,'fig');             %gcf(現在表示された図)をファイル名fnameでfig形式で保存

%---------------------------------
% ８： event関数

% event関数ではodeの積分にてvalueに設定したパラメータが0になる点を検出し時刻などを記録できる．
% 今回はballが地面についた瞬間を検出したいので，valueにx(1)(=y)を設定する
% isterminalを1に設定すると，検出の瞬間にodeの積分処理を停止できる．
% 今回は跳ね返りの際に初速度の向きと大きさを更新して再び積分を行うため，検出と同時に積分処理を停止し初期値更新を行う．
% directionはvalueパラメータが0になる際の検出の方向を設定できる．
% 今回はballが落下し地面につく際の検出を行うためx(1)=0はx(1)が減少する方向で検出できればよい．

function [value,isterminal,direction] = events(t,x)
    value = x(1);     % x(1) = 0 を検出
    isterminal = 1;   % x(1) = 1 で積分を中止
    direction = -1;   % x(1) = 0 を検出する点を値が減少しながら近づく場合のみに限定する．
end

%---------------------------------
