#  シミュレーションを実行するメインプログラム

# Copyright 2024 Tsuyoshi Inoue. All Rights Reserved.
# Porting from MATLAB to Python by Liu Bo, 2024.

#  ---------------------------------
# １：ライブラリのインポート
#  import library

import numpy as np
import matplotlib
import matplotlib.pyplot as plt
from scipy.integrate import odeint
from matplotlib.animation import FuncAnimation, FFMpegWriter
import scipy.io as sio
from sub_particle import sub_particle

# 日本語フォントを指定（例: 'MS Gothic', 'IPAexGothic', 'Meiryo', 'Yu Gothic' など）
matplotlib.rcParams['font.family'] = 'MS Gothic'

#  ---------------------------------
# ２：図の初期化
plt.close('all')

#---------------------------------
# ３：定数の定義
# definition of constant values

# 重力加速度
# gravitational constant
g = 9.81        # m/s^2

# 物体に関するパラメータ
# body parameters

# 質量マトリックス
# mass matrix

m = 2
M = np.diag([m, m])
Mr = np.linalg.inv(M)

# 外力ベクトル
# External force vector

# gravitational force vector
Q = np.array([0, -m * g])

# ---------------------------------
# ４：初期条件（初期位置，初期速度）の定義
# initial condition(initial position and initial velocity)
x0 = 0.0
y0 = 1
dx0 = 3
dy0 = 1
y0 = [x0,y0,dx0,dy0]       # 状態変数ベクトルの初期値

#---------------------------------
# ５：数値シミュレーションの時間に関するパラメータの定義
# time parameters
t0 = 0      # 開始時刻 Integration start time
tf = 1      # 終了時刻 Integration end time 
step = 0.02     # 時間増分 Integration step
t = np.arange(t0, tf+step, step)       # 時間ベクトル Integration time vector

#---------------------------------
# ６：数値シミュレーションの実行
# numerical integration

# odeintの説明
# y=odeint('１階の運動方程式を示す関数名',初期条件,[開始時刻:時間増分:終了時刻],args=(追加の引数,))
# 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

result = odeint(sub_particle, y0, t,args=(Mr,Q))

# Save result as .mat file
sio.savemat('result.mat',{'result':result})

# --------------------------------
# ７：解析結果の時刻歴と軌道の描画

# 時刻歴のプロット
# time history
plt.figure(1)   # % 図1フレームを描画

plt.subplot(4,1,1)      # 4行1列の構成で図を描く．そのうちの1枚目を指定
plt.plot(t,result[:,0],'r-')    # 状態変数yの第1列要素,すなわち変位xをtに対してプロット
plt.xlabel('time (s)')      # 図のx軸のラベル指定
plt.ylabel('x (m)')         # 図のy軸のラベル指定
plt.grid(True)              # 格子線あり

plt.subplot(4,1,2)          # 4行1列の構成の図のうちの2枚目を指定
plt.plot(t,result[:,1],'r-')    # 状態変数yの第2列要素,すなわち変位yをtに対してプロット
plt.xlabel('time (s)')      # 図のx軸のラベル指定
plt.ylabel('y (m)')         # 図のy軸のラベル指定
plt.grid(True)              # 格子線あり

plt.subplot(4,1,3)          # 4行1列の構成の図のうちの3枚目を指定
plt.plot(t,result[:,2],'r-')    # 状態変数yの第2列要素,すなわち速度dx/dtをtに対してプロット
plt.xlabel('time (s)')      # 図のx軸のラベル指定
plt.ylabel('dx/dt (m/s)')   # 図のy軸のラベル指定
plt.grid(True)              # 格子線あり

plt.subplot(4,1,4)          # 4行1列の構成の図のうちの4枚目を指定
plt.plot(t,result[:,3],'r-')    # 状態変数yの第2列要素,すなわち速度dx/dtをtに対してプロット
plt.xlabel('time (s)')      # 図のx軸のラベル指定
plt.ylabel('dy/dt (m/s)')   # 図のy軸のラベル指定
plt.grid(True)              # 格子線あり

plt.xticks(fontsize=11)     # フォントサイズ指定
plt.yticks(fontsize=11)     # フォントサイズ指定
plt.tight_layout()          # すべてのサブプロットのレイアウトを自動的に調整して、Figure のサイズに適合し、重なりを回避します
plt.savefig('time_history.png')     # 図の名前の定義

# 軌道のプロット
# Plotting trajectory
plt.figure(2)
plt.plot(result[:,0],result[:,1],'r-')      # x-y座標への物体軌道のプロット
plt.xlabel('x (m)')
plt.ylabel('y (m)')
plt.axis([0, 3.5, -2, 1.5])     # 軸範囲の設定  
plt.xticks(fontsize=14)     # フォントサイズ指定
plt.yticks(fontsize=14)     # フォントサイズ指定
plt.grid(True)              # 格子線あり
plt.tight_layout()          # すべてのサブプロットのレイアウトを自動的に調整して、Figure のサイズに適合し、重なりを回避します
plt.savefig('particle_xy.png')  # 図の名前の定義

# --------------------------------
# ８：アニメーション
# Animation
n = len(t)
# Update 関数、アニメーション フレームを更新するために反復ごとに 1 回呼び出されます
def update(i):
    plt.clf()   #　現在のグラフィックをクリア
    plt.plot(result[i-1,0],result[i-1,1],'ro')  # アニメーションフレームを描画する
    plt.axis([0,3.5,-2,1.5])        # 座標軸の設定
    plt.gca().set_aspect('equal',adjustable='box')  # 座標軸プロポーショナルスケーリングの設定
    plt.grid(True)  # 格子線あり

# グラフィックスオブジェクトを作成する
fig = plt.figure(3)

# アニメーションオブジェクトの作成
ani = FuncAnimation(fig, update, frames=n,interval=20)

# アニメーションをビデオとして保存
writerName = FFMpegWriter(fps=30)   #ビデオ ライター オブジェクトを作成し、フレーム レートを 30fps に設定します
ani.save('particle.mp4', writer=writerName)  # mp4形式で保存
ani.save('particle.gif', writer=writerName)  # gif形式で保存

plt.show()  # アニメーションを表示

# ---------------------------------
