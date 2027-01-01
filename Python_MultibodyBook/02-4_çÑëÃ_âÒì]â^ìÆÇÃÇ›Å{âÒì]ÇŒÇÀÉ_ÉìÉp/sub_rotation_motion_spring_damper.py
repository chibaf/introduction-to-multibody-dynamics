# シミュレーションでソルバーodeintで解く対象を記述したサブプログラム

# Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.
# Porting from MATLAB to Python by Liu Bo, 2024.

#  ---------------------------------
# １：ライブラリのインポート
#  import library
import numpy as np
# Define the ub_rotation_motion_spring_damper function

def sub_rotation_motion_spring_damper(y,t,k_th,theta0,c_th,Jr):

    #   ---------------------------------
    # ２：１階の微分方程式として運動方程式を記述

    q = y[0]    # 角度
    v = y[1]    # 角速度

    # 一般化外力ベクトル
    n_ext = 1.0*np.sin(t)
    # モーメント方程式
    n = -k_th*(q-theta0)-c_th*v+n_ext

    # １階の微分方程式表記
    dq = v      # 角度の微分
    dv = Jr *n  # 角速度の微分

    dy = np.array([dq,dv])  # １階の微分方程式全体を組み合わせ

    return dy