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
from sub_rotation_motion import sub_rotation_motion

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

l = 1
J = 10
Jr = 1/J

# ---------------------------------
# ４：初期条件（初期位置，初期速度）の定義
# initial condition(initial position and initial velocity)
theta0 = np.pi/6
dtheta0 = 0
y0 = np.array([theta0,dtheta0])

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

result = odeint(sub_rotation_motion,y0,t,args=(Jr,))

# Save result as .mat file
sio.savemat('result.mat',{'result':result})

# --------------------------------
# ７：解析結果の時刻歴と接触力の描画
# time history

plt.figure(1)

plt.subplot(2,1,1)              # 2行1列の図の1枚目
plt.plot(t,result[:,0],'r-')    # 状態変数yの第1列要素,すなわち変位xをtに対してプロット
plt.xlabel('time (s)')          # 図のx軸のラベル指定
plt.ylabel('$\\theta$ (rad)')      # 図のy軸のラベル指定
plt.grid(True)                  # 格子線あり
plt.ylim([0, 12])               # 軸範囲の設定
plt.yticks(range(0,13,4))       

plt.subplot(2,1,2)
plt.plot(t,result[:,1],'r-')
plt.xlabel('time (s)')
plt.ylabel('$\\omega$ (rad/s)')
plt.grid(True)
plt.yticks(np.arange(0,2.1,0.5))

plt.tight_layout()
plt.savefig('time_history.png')

# --------------------------------
# 軌道のプロット
# Plotting trajectory
plt.figure(2)
n = len(t)
for i in range(0, n, 20):
    # バーの端のx座標とy座標を計算
    rx = l * np.cos(result[i,0])
    ry = l * np.sin(result[i,0])
    # バーをプロット
    plt.plot([-rx, rx],[-ry, ry], linewidth=4)

plt.axis([-2,2,-2,2])
plt.gca().set_aspect('equal',adjustable='box')
plt.grid(True)
plt.xlabel('x(m)')
plt.ylabel('y(m)')

plt.tight_layout()
plt.savefig('planar rotating bar.png')

# --------------------------------
# ８：アニメーション
# Animation
n = len(t)
# Update 関数、アニメーション フレームを更新するために反復ごとに 1 回呼び出されます
def update(i):
    plt.clf()   #　現在のグラフィックをクリア
    rx = l * np.cos(result[i,0])
    ry = l * np.sin(result[i,0])
    x = np.linspace(-rx, rx, 100)
    y = np.linspace(-ry, ry, 100)
    plt.plot(x,y,'ro',linewidth=4)  # アニメーションフレームを描画する
    range = 2
    plt.axis([-range,range,-range,range])        # 座標軸の設定
    plt.gca().set_aspect('equal',adjustable='box')  # 座標軸プロポーショナルスケーリングの設定
    plt.grid(True)  # 格子線あり

# グラフィックスオブジェクトを作成する
fig = plt.figure(3)

# #アニメーションオブジェクトの作成
ani = FuncAnimation(fig, update, frames=n,interval=20)

# # アニメーションをビデオとして保存
writerName = FFMpegWriter(fps=30)   #ビデオ ライター オブジェクトを作成し、フレーム レートを 30fps に設定します
ani.save('rotating_bar.mp4', writer=writerName)  # mp4形式で保存
ani.save('rotating_bar.gif', writer=writerName)  # gif形式で保存

plt.show()  # アニメーションを表示

# ---------------------------------