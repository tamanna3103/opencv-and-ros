#!/usr/bin/env python3

import math

WHEEL_RADIUS = 0.14
BOT_RADIUS = 0.68

def inverse_kinematics(vx, vy, omega):

    #write your implementation  here

    #TODO: Get your wheel radius and coordinates from urdf and implent your function
    r = WHEEL_RADIUS
    L = BOT_RADIUS
    # firstly we consider linear contribution along each wheel :
    # v_left  = +vx - L*omega considering contribution of vx in same direction to that of left wheel as all three wheela are 120 degree apart
    # v_right = -0.5*vx - sqrt(3)/2*vy - L*omega , here 1/2of vx means cos60 and root3/2 means sin60 component of vy that lies opposite to the motion of v right tangentially to the cnetre rotation
    # v_rear  = -0.5*vx + sqrt(3)/2*vy - L*omega ,similarly took coponent of vx and vy for tangential direction of wheel along the centre of robot rotation

    v_left = vx - L * omega

    v_right = (
        -0.5 * vx
        - (math.sqrt(3) / 2.0) * vy
        - L * omega
    )

    v_rear = (
        -0.5 * vx
        + (math.sqrt(3) / 2.0) * vy
        - L * omega    )
    # then final angular velocity of each wheel = linear velocity / wheel radius
    wl = v_left / r
    wr = v_right / r
    wb = v_rear / r

    return wl, wr, wb


def main():

    vx = float(input("vx (m/s): "))
    vy = float(input("vy (m/s): "))
    omega = float(input("omega (rad/s): "))

    wl, wr, wb = inverse_kinematics(vx, vy, omega)

    print(f"\nLeft wheel  : {wl:.3f} rad/s")
    print(f"Right wheel : {wr:.3f} rad/s")
    print(f"Rear wheel  : {wb:.3f} rad/s")


if __name__ == "__main__":
    main()