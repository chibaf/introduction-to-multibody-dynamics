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
import sub_rotation_motion_spring_damper

matplotlib.rcParams['font.family'] = 'MS Gothic'

#  ---------------------------------
# 2：図の初期化
plt.close('all')

#---------------------------------
# ３：定数の定義
# definition of constant values

# 重力加速度
# gravitational constant
g = 9.81        # m/s^2

# 物体に関するパラメータ
# body parameters

l = 1           # m
J = 10          # kgm^2
Jr = 1/J
k_th = 100
theta0 = 135/180*np.pi     # %平衡位置の角度(初期条件ではない)
c_th = 10

# ---------------------------------
# ４：初期位置，初期速度
# initial position and angular velocity
th0 = np.pi/6
dth0 = 0
y0 = np.array([th0,dth0])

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

result = odeint(sub_rotation_motion_spring_damper.sub_rotation_motion_spring_damper,y0,t,args=(k_th,theta0,c_th,Jr))

# Save result as .mat file
sio.savemat('result.mat',{'result':result})

# --------------------------------
# ７：解析結果の時刻歴と接触力の描画
# time history
# 時刻歴
plt.figure(1)

plt.subplot(2,1,1)              # 2行1列の図の1枚目
plt.plot(t,result[:,0],'r-')    # 状態変数yの第1列要素,すなわち変位xをtに対してプロット
plt.xlabel('time (s)')          # 図のy軸のラベル指定
plt.ylabel('$\\theta$ (rad)')	# 図のy軸のラベル指定

plt.grid(True)                  # 格子線あり
plt.yticks(range(0,5,1))

plt.subplot(2,1,2)              # 2行1列の図の1枚目
plt.plot(t,result[:,1],'r-')
plt.xlabel('time (s)')
plt.ylabel('$\\omega$ (rad/s)')
plt.grid(True)
plt.ylim([-4,6])

plt.tight_layout()
plt.savefig('time_history.png')

# 軌道のプロット
# Plotting trajectory
plt.figure(2)
n = len(t)
for i in range(0,n,20):
    rx = l * np.cos(result[i,0])
    ry = l * np.sin(result[i,0])

    plt.plot([-rx,rx],[-ry,ry],linewidth=4)

    rx1 = 2*l*np.cos(theta0)
    rx2 = 2*l*np.sin(theta0)
    plt.plot([-rx1,rx1],[-rx2,rx2],'r')

plt.axis([-2,2,-2,2])
plt.gca().set_aspect('equal',adjustable='box')
plt.grid(True)
plt.xlabel('x(m)')  # x軸（メートル）
plt.ylabel('y(m)')  # y軸（メートル）

plt.tight_layout()  # レイアウト調整
plt.savefig('planar rotating bar.png')  # 画像保存

# --------------------------------
# ８：アニメーション
# Animation
def update(frame):
    plt.clf()       # グラフをクリア
    
    rx = l * np.cos(result[frame,0])        # バーのx座標
    ry = l * np.sin(result[frame,0])        # バーのy座標
    
    plt.plot([-rx, rx], [-ry, ry], linewidth=4)     # バーを描画
    plt.plot([-2 * l * np.cos(theta0), 2 * l * np.cos(theta0)], [-2 * l * np.sin(theta0), 2 * l * np.sin(theta0)], 'r') # 回転中心を描画
    plt.axis([-2, 2, -2, 2])        # 軸範囲を設定
    plt.grid(True)                  # グリッドを表示

fig = plt.figure(3)

# アニメーションオブジェクトの作成
ani = FuncAnimation(fig, update, frames=n,interval=20)

# 動画保存
writerName = FFMpegWriter(fps=30)
ani.save('rotating_bar.mp4', writer=writerName)
ani.save('rotating_bar.gif', writer=writerName)

plt.show()  # グラフ表示

# ---------------------------------
