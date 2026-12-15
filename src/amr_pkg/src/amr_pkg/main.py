#!/usr/bin/env python3

from time import sleep
from amr_pkg import *

map_path = 'amr_pkg/maps/demo_site.yaml'  # 地圖路徑

param = Param(
    linear_vel=0.45,     # 移動速度上限 m/s
    angular_vel=0.8,     # 旋轉速度上限 rad/s
    xy_tolerance=0.10,    # 位置容許誤差 m
    yaw_tolerance=0.15,   # 角度容許誤差 rad
)

def main():
    amr.set_goal(0, 0, 0)
    amr.navigate(1, -1, 0, 0, 0.7071, 0.7071)
    sleep(1)
    amr.navigate(2, -3, 0, 0, 0.7071, 0.7071)
    amr.move(50, 0, 0)
    sleep(1)
    amr.move(0, 0, 90)
    sleep(1)
    amr.move(0, 0, -90)
    amr.navigate(3, -3, 0, 0, 0.7071, 0.7071)
    amr.stop()

if __name__ == "__main__":
    main()
