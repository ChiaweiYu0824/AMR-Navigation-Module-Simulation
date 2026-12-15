#!/usr/bin/env python3

from time import sleep
from amr_pkg import *

map_path = 'amr_pkg/maps/Map_400x400.yaml'  # 地圖路徑

param = Param(
    linear_vel=0.45,     # 移動速度上限 m/s
    angular_vel=0.8,     # 旋轉速度上限 rad/s
    xy_tolerance=0.10,    # 位置容許誤差 m
    yaw_tolerance=0.15,   # 角度容許誤差 rad
)

def main():
    amr.set_goal(0, 0, 0)
    amr.navigate(2.863, 0.111, 0, 0, 0.012, 0.999)
    sleep(1)
    amr.navigate(1.370, -1.057, 0, 0, 0.0754, 0.997)
    sleep(1)
    amr.navigate(0.063, -0.772, 0, 0, 0.735, 0.677)
    sleep(1)
    amr.navigate(3.038, -2.704, 0, 0, -0.672, 0.739)
    amr.stop()

if __name__ == "__main__":
    main()
