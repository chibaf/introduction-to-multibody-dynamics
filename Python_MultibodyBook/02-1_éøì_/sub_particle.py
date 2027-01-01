# シミュレーションでソルバーodeintで解く対象を記述したサブプログラム

# Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.
# Porting from MATLAB to Python by Liu Bo, 2024.

#  ---------------------------------
# １：ライブラリのインポート
#  import library
import numpy as np

def sub_particle(y,t,Mr,Q):

    #   ---------------------------------
    # ２：１階の微分方程式として運動方程式を記述
    # 配位ベクトル(x,y)
    q = np.array([y[0],y[1]])

    # 速度ベクトル(dx/dt,dy/dt)
    v = np.array([y[2], y[3]])

    # １階の微分方程式表記
    dq = v  #   dq/dt=v
    dv = np.dot(Mr, Q)  # dv/dt=inv(M)*Q

    # １階の微分方程式全体を組み合わせ
    dy = np.concatenate((dq, dv))

    return dy