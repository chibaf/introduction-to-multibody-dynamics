# シミュレーションでソルバーodeintで解く対象を記述したサブプログラム

# Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.
# Porting from MATLAB to Python by Liu Bo, 2024.

#  ---------------------------------
# １：ライブラリのインポート
#  import library
import numpy as np

def sub_planar_rotating_bar_k_c(y,t,k,c,k_th,theta0,c_th,n_extamp,F_ext,Fg,Mr):

    # 配位ベクトル
    q = np.array([y[0],y[1],y[2]])
    # 速度ベクトル
    v = np.array([y[3],y[4],y[5]])

    # Qkc = Qk + Qc, 並進ばね平衡点は原点より-k(xG-x0)=-kxG=-kq1 
    Qkc = np.array([-k*q[0]-c*v[0],-k*q[1]-c*v[1],-k_th*(q[2]-theta0)-c_th*v[2]])
    n_ext = n_extamp * np.sin(t)

    Q_ext = np.append(F_ext,n_ext)

    Q = Qkc + np.append(Fg,0) + Q_ext

    #   ---------------------------------
    # ２：１階の微分方程式として運動方程式を記述
    dq = v
    dv = np.dot(Mr,Q)
    # １階の微分方程式全体を組み合わせ
    dy = np.append(dq,dv)

    return dy