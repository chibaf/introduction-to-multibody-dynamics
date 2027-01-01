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
import sub_planar_rotating_bar_k_c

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
g = 9.81

# 物体に関するパラメータ
# body parameters
m = 2
l = 0.3
J= m*l**2/12
M = np.diag([m, m,J])
Mr = np.linalg.inv(M)
k = 100             # N/m
c = 1               # Ns/m

k_th = 10
theta0 = 45/180*np.pi       # 平衡角度（初期角度ではない
c_th = 0.01

# 外力ベクトル
# External force vector
F_extx  = 0
F_exty  = -3
F_ext = np.array([F_extx,F_exty])
n_extamp = 10

Fg = np.array([0,-m*g])

# ---------------------------------
# ４：初期条件（初期位置，初期速度）の定義
# initial condition(initial position and initial velocity)

x0 = 0.01
y0 = 0
dx0 = 1
dy0 = 1
th0 = np.pi/2
Omega0 = 3
y0 = np.array([x0,y0,th0,dx0,dy0,Omega0])

#---------------------------------
# ５：数値シミュレーションの時間に関するパラメータの定義
# time parameters

t0 = 0      # 開始時刻 Integration start time
tf = 10      # 終了時刻 Integration end time 
step = 0.05     # 時間増分 Integration step
t = np.arange(t0, tf+step, step)       # 時間ベクトル Integration time vector


#---------------------------------
# ６：数値シミュレーションの実行
# numerical integration

# odeintの説明
# y=odeint('１階の運動方程式を示す関数名',初期条件,[開始時刻:時間増分:終了時刻],args=(追加の引数,))
# 運動方程式が解かれた結果が時間ベクトルtと積分結果yが出力，左辺に格納される

result = odeint(sub_planar_rotating_bar_k_c.sub_planar_rotating_bar_k_c, y0, t,args=(k,c,k_th,theta0,c_th,n_extamp,F_ext,Fg,Mr))

# Save result as .mat file
sio.savemat('result.mat',{'result':result})

# --------------------------------
# ７：解析結果の時刻歴の描画
# time history

# 時刻歴のプロット
plt.figure(1)

plt.subplot(3,1,1)
plt.plot(t,result[:,0],'r-')
plt.xlabel('time (s)')
plt.ylabel('x (m)')
plt.grid(True)
plt.yticks(np.arange(-0.1,0.2,0.1))

plt.subplot(3,1,2)
plt.plot(t,result[:,1],'r-')
plt.xlabel('time (s)')
plt.ylabel('y (m)')
plt.grid(True)
plt.ylim([-2,2])
plt.yticks(np.arange(-2,2,2))

plt.subplot(3,1,3)
plt.plot(t,result[:,2],'r-')
plt.xlabel('time (s)')
plt.ylabel('$\\theta$ (rad)')
plt.grid(True)
plt.ylim([-1,3])
plt.yticks(np.arange(-1,2,3))

plt.tight_layout()
plt.savefig('time_history.png')

# 軌道のプロット
# Plotting trajectory
plt.figure(2)
n = len(t)
# Update 関数、アニメーション フレームを更新するために反復ごとに 1 回呼び出されます
for i in range(0,n+1,20):
    point1 = np.array([l*np.cos(result[i,2]), l*np.sin(result[i,2])]) + [result[i,0],result[i,1]]
    point2 = np.array([-l*np.cos(result[i,2]), -l*np.sin(result[i,2])]) + [result[i,0],result[i,1]]

    # plot([始点x,終点x],[始点y,終点y])
    plt.plot([point1[0],point2[0]],[point1[1],point2[1]],linewidth=4)

plt.axis([-1,1,-1,1])
plt.gca().set_aspect('equal',adjustable='box')
plt.grid(True)
plt.xlabel('x(m)')
plt.ylabel('y(m)')

plt.tight_layout()
plt.savefig('planar rotating bar.png')

# --------------------------------
# ８：アニメーション
# Animation
def update(i):
    plt.clf()
    
    point1 = np.array([l*np.cos(result[i,2]), l*np.sin(result[i,2])]) + [result[i,0],result[i,1]]
    point2 = np.array([-l*np.cos(result[i,2]), -l*np.sin(result[i,2])]) + [result[i,0],result[i,1]]
    # plot([始点x,終点x],[始点y,終点y])
    plt.plot([point1[0],point2[0]],[point1[1],point2[1]],linewidth=4)   # 線分のプロット
    plt.axis([-1,1,-1,1])                                                 # 座標軸の設定
    plt.gca().set_aspect('equal',adjustable='box')
    plt.grid(True)

# グラフィックスオブジェクトを作成する
fig = plt.figure(3)

# アニメーションオブジェクトの作成
# Build an animation object
ani = FuncAnimation(fig, update, frames=n,interval=20)

# アニメーションをビデオとして保存
# Save video
writerName = FFMpegWriter(fps=30)   #ビデオ ライター オブジェクトを作成し、フレーム レートを 30fps に設定します
ani.save('planar_rotating_bar.mp4', writer=writerName)  # mp4形式で保存
ani.save('planar_rotating_bar.gif', writer=writerName)  # gif形式で保存


plt.show()

# ---------------------------------
