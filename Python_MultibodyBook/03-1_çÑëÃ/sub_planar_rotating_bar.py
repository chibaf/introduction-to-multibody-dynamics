# シミュレーションでソルバーodeintで解く対象を記述したサブプログラム

# Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.
# Porting from MATLAB to Python by Liu Bo, 2024.

#  ---------------------------------
# １：ライブラリのインポート
#  import library
import numpy as np

def sub_planar_rotating_bar(y,t,FA,nA,Mr):

    # 配位ベクトル 
    q = np.array([y[0],y[1],y[2]])
    # 速度ベクトル
    v = np.array([y[3],y[4],y[5]])

    Q = np.append(FA,nA)

    #   ---------------------------------
    # ２：１階の微分方程式として運動方程式を記述
    dq = v       #  dq/dt=v
    dv = np.dot(Mr,Q)
    
    # １階の微分方程式全体を組み合わせ
    dy = np.append(dq,dv)

    return dy