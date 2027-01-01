# シミュレーションでソルバーodeintで解く対象を記述したサブプログラム

# Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.
# Porting from MATLAB to Python by Liu Bo, 2024.

#  ---------------------------------
# １：ライブラリのインポート
#  import library
import numpy as np

def sub_rotation_motion(y,t,Jr):

    # 一般化外力ベクトル
    F = 10* np.sin(t)

    #   ---------------------------------
    # ２：１階の微分方程式として運動方程式を記述
    # 配位ベクトル
    q = y[0]

    # 速度ベクトル
    v = y[1]

    # １階の微分方程式表記
    dq = v      #   dq/dt=v
    dv = Jr * F

    # １階の微分方程式全体を組み合わせ
    dy = np.array([dq,dv])

    return dy