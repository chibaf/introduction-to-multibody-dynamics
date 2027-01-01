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
from matplotlib.animation import FuncAnimation
import scipy.io as sio
from matplotlib.animation import FFMpegWriter
import sub_planar_rotating_bar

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
m = 2
l = 0.1
J= m*l**2/12
M = np.diag([m, m,J])
Mr = np.linalg.inv(M)

# 外力ベクトル
# External force vector
Fx = 0
Fy = -m*g
FA = np.array([Fx, Fy])
nA = 0.02

# ---------------------------------
# ４：初期位置，初期速度
# initial position and angular velocity
x0 = 0.1
y0 = 1
dx0 = 2
dy0 = 6
theta0 = 10*np.pi/180
Omega0 = 0
y0 = np.array([x0,y0,theta0,dx0,dy0,Omega0])

#---------------------------------
# ５：数値シミュレーションの時間に関するパラメータの定義
# time parameters

t0 = 0      # 開始時刻 Integration start time
tf = 3      # 終了時刻 Integration end time 
step = 0.05     # 時間増分 Integration step
t = np.arange(t0, tf+step, step)       # 時間ベクトル Integration time vector

#---------------------------------
# ６：数値シミュレーションの実行
# numerical integration

# odeintの説明
# y=odeint('１階の運動方程式を示す関数名',初期条件,[開始時刻:時間増分:終了時刻],args=(追加の引数,))
# 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

result = odeint(sub_planar_rotating_bar.sub_planar_rotating_bar, y0, t,args=(FA,nA,Mr))

# Save result as .mat file
sio.savemat('result.mat',{'result':result})

# --------------------------------
# ７：解析結果の時刻歴の描画
# time history

# 時刻歴のプロット
plt.figure(1)

plt.subplot(3,1,1)              # 3行1列の図の1枚目
plt.plot(t,result[:,0],'r-')    # 状態変数resultの第1列要素
plt.xlabel('time (s)')          # 図のx軸のラベル指定
plt.ylabel('x (m)')             # 図のy軸のラベル指定
plt.grid(True)                  # 格子線あり

plt.subplot(3,1,2)
plt.plot(t,result[:,1],'r-')
plt.xlabel('time (s)')
plt.ylabel('y (m)')
plt.grid(True)

plt.subplot(3,1,3)
plt.plot(t,result[:,2],'r-')
plt.xlabel('time (s)')
plt.ylabel('$\\theta$ (rad)')
plt.grid(True)

plt.tight_layout()
plt.savefig('time_history.png')

##
plt.figure(2)

plt.subplot(6,1,1)
plt.plot(t,result[:,0],'r-')
plt.xlabel('time (s)')
plt.ylabel('x (m)')
plt.grid(True)

plt.subplot(6,1,2)
plt.plot(t,result[:,1],'r-')
plt.xlabel('time (s)')
plt.ylabel('y (m)')
plt.grid(True)

plt.subplot(6,1,3)
plt.plot(t,result[:,2],'r-')
plt.xlabel('time (s)')
plt.ylabel('$\\theta$ (rad)')
plt.grid(True)

plt.subplot(6,1,4)
plt.plot(t,result[:,3],'r-')
plt.xlabel('time (s)')
plt.ylabel('Vx (m/s)')
plt.grid(True)

plt.subplot(6,1,5)
plt.plot(t,result[:,4],'r-')
plt.xlabel('time (s)')
plt.ylabel('Vy (m/s)')
plt.grid(True)

plt.subplot(6,1,6)
plt.plot(t,result[:,5],'r-')
plt.xlabel('time (s)')
plt.ylabel('$\\omega$ (rad/s)')
plt.grid(True)

plt.tight_layout()
plt.savefig('time_history2.png')

# 軌道のプロット
# Plotting trajectory
plt.figure(3)
n = len(t)
# Update 関数、アニメーション フレームを更新するために反復ごとに 1 回呼び出されます
for i in range(0,n+1,2):
    point1 = np.array([l*np.cos(result[i,2]), l*np.sin(result[i,2])]) + [result[i,0],result[i,1]]
    point2 = np.array([-l*np.cos(result[i,2]), -l*np.sin(result[i,2])]) + [result[i,0],result[i,1]]

    # plot([始点x,終点x],[始点y,終点y])
    plt.plot([point1[0],point2[0]],[point1[1],point2[1]],linewidth=4)   #線分のプロット

plt.axis([0,3,0,3])     # 座標軸の設定
plt.gca().set_aspect('equal',adjustable='box')  # 座標軸プロポーショナルスケーリングの設定
plt.grid(True)          # 格子線あり
plt.xlabel('x(m)')
plt.ylabel('y(m)')

plt.tight_layout()
plt.savefig('planar rotating bar xy.png')

# --------------------------------
# ８：アニメーション
# Animation
def update(i):
    plt.clf()
    
    point1 = np.array([l*np.cos(result[i,2]), l*np.sin(result[i,2])]) + [result[i,0],result[i,1]]
    point2 = np.array([-l*np.cos(result[i,2]), -l*np.sin(result[i,2])]) + [result[i,0],result[i,1]]
    # plot([始点x,終点x],[始点y,終点y])
    plt.plot([point1[0],point2[0]],[point1[1],point2[1]],linewidth=4)   # 線分のプロット
    plt.axis([0,3,0,3])                                                 # 座標軸の設定
    plt.gca().set_aspect('equal',adjustable='box')
    plt.grid(True)

# グラフィックスオブジェクトを作成する
fig = plt.figure(4)

# アニメーションオブジェクトの作成
ani = FuncAnimation(fig, update, frames=n,interval=20)  

# アニメーションをビデオとして保存
writerName = FFMpegWriter(fps=30)   #ビデオ ライター オブジェクトを作成し、フレーム レートを 30fps に設定します
ani.save('planar_rotating_bar.mp4', writer=writerName)  # mp4形式で保存
ani.save('planar_rotating_bar.gif', writer=writerName)  # gif形式で保存

plt.show()

# ---------------------------------
