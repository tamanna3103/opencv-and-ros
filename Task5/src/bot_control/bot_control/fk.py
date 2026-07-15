#!/usr/bin/env python3

import math

WHEEL_RADIUS = 0.14
BOT_RADIUS = 0.68

def forward_kinematics(omega_left, omega_right, omega_rear):

    #write your implementation here
    r = WHEEL_RADIUS
    L = BOT_RADIUS

    wl = omega_left
    wr = omega_right
    wb = omega_rear

    vx = r * (2.0 * wl - wr - wb) / 3.0
#as we have calculated wl,wr,wb using equations of inverse kinematics similarly we have derive values of vx,vy and omega using those quations by solving the three equations of inverse kinematics
    vy = r * (wb - wr) / math.sqrt(3)

    omega = -r * (wl + wr + wb) / (3.0 * L)

    return vx, vy, omega


def main():

    wl = float(input("Left wheel (rad/s): "))
    wr = float(input("Right wheel (rad/s): "))
    wb = float(input("Rear wheel (rad/s): "))

    vx, vy, omega = forward_kinematics(
        wl,
        wr,
        wb
    )

    print(f"\nvx     : {vx:.3f} m/s")
    print(f"vy     : {vy:.3f} m/s")
    print(f"omega  : {omega:.3f} rad/s")


if __name__ == "__main__":
    main()