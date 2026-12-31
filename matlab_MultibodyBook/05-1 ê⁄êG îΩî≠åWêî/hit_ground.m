% ソルバーで解く際のeventプログラム
%
% Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.

function [value, isterminal, direction] = hit_ground(t, y)
    value = y(2);        % y(2) = 0 に達したらイベント
    isterminal = 1;      % イベント時にODEを停止
    direction = -1;      % y(2)が上から下に向かうときだけ検出
end