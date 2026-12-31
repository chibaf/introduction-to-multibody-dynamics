% シミュレーションを実行するメインコード
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.


%---------------------------------
% １：ワークスペースの初期化，図の初期化

clear all
close all

%---------------------------------
% ３：定数の定義
% definition of constant values

% body parameters
% 物体に関するパラメータ

m=1;

% parameters of contact force model
% 弾性力モデルのパラメータ

kc=1.0e3;		% spring coefficient

cr=[0.5:0.02:1];
n_cr=length(cr);

%---------------------------------
% ６：解析の実行

for i_cr=1:n_cr

	zeta=- log(cr(i_cr))/sqrt(pi^2+log(cr(i_cr))^2);
	cc(i_cr)=2*zeta*sqrt(m*kc);
	
end

%---------------------------------
% ７：解析結果の描画

figure(1)
	plot(cr(:),cc(:),'ro-')
	hold on
    grid on

    xlabel('coefficient of restitution c_{res}')
    ylabel('equivalant damping coefficient c_c')

    set(findobj(gcf, 'Type', 'Axes'), 'FontSize', 15) 
    fname=strcat('cr vs cc.fig');
    saveas(gcf,fname,'fig');

%---------------------------------

