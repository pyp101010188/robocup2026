from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor
from pybricks.parameters import Color, Direction, Port
from pybricks.tools import wait

hub = PrimeHub()
right_motor = Motor(Port.A, Direction.COUNTERCLOCKWISE)
left_motor  = Motor(Port.D, Direction.COUNTERCLOCKWISE)
sensor_L = ColorSensor(Port.E)
sensor_R = ColorSensor(Port.F)

Kp = 3
Ki = 0.0
Kd = 0
BASE_SPEED   = 900
SLOW_SPEED   = 300
ALIGN_SPEED  = 200
TURN_POWER   = 150
TURN_TOL     = 1      

integral   = 0
last_error = 0


def set_accel(value=1000):
    left_motor.control.limits(acceleration=value)
    right_motor.control.limits(acceleration=value)


def pid(target_angle, base_speed, reverse=False):
    global integral, last_error
    error      = target_angle - hub.imu.heading()
    integral  += error
    pid_value  = (Kp * error + Ki * integral + Kd * (error - last_error)) * 10
    last_error = error

    if not reverse:
        left_motor.run(-base_speed + pid_value)
        right_motor.run( base_speed + pid_value)
    else:
        left_motor.run( base_speed + pid_value)
        right_motor.run(-base_speed + pid_value)

    wait(10)


def turn(target_angle):
    power = TURN_POWER if target_angle >= hub.imu.heading() else -TURN_POWER
    while abs(hub.imu.heading() - target_angle) > TURN_TOL:
        left_motor.run(power)
        right_motor.run(power)
        wait(5)
    left_motor.hold()
    right_motor.hold()


def align_center(target_angle, reverse=False):
    global integral, last_error

    while True:
        cl = sensor_L.color()
        cr = sensor_R.color()

        if cl == Color.RED and cr == Color.RED:
            left_motor.hold()
            right_motor.hold()
            break

        error      = target_angle - hub.imu.heading()
        integral  += error
        pid_value  = (Kp * error + Ki * integral + Kd * (error - last_error)) * 10
        last_error = error
        spd = ALIGN_SPEED

        if cl == Color.RED:
            left_motor.hold()
            right_motor.run((spd + pid_value) if not reverse else -(spd + pid_value))
        elif cr == Color.RED:
            right_motor.hold()
            left_motor.run(-(spd + pid_value) if not reverse else (spd + pid_value))
        else:
            left_motor.run( -spd + pid_value if not reverse else  spd + pid_value)
            right_motor.run( spd + pid_value if not reverse else -spd + pid_value)

        wait(10)


def drive(coord, target, target_angle, reverse, axis):

    global integral, last_error
    integral = last_error = 0

    turn(target_angle)
    speed = BASE_SPEED
    prev_L = sensor_L.color()
    prev_R = sensor_R.color()

    while coord != target:
        pid(target_angle, speed, reverse)

        cur_L = sensor_L.color()
        cur_R = sensor_R.color()

        blue_detected = (
            (cur_L == Color.BLUE and prev_L == Color.WHITE) or
            (cur_R == Color.BLUE and prev_R == Color.WHITE)
        )

        if blue_detected:
            coord += 1 if not reverse else -1
            print(f"{axis.upper()} = {coord}")

            if abs(target - coord) == 0:
                speed = SLOW_SPEED


            while sensor_L.color() != Color.RED and sensor_R.color() != Color.RED:
                pid(target_angle, speed, reverse)
                wait(5)

            align_center(target_angle, reverse)

        prev_L = cur_L
        prev_R = cur_R
        wait(20)

    left_motor.hold()
    right_motor.hold()
    wait(100)
    set_accel()
    return coord


def go_x(x, target_x):
    reverse = x > target_x
    angle   = 0 if not reverse else 180
    return drive(x, target_x, angle, reverse, )


def go_y(y, target_y):
    reverse = y > target_y
    return drive(y, target_y, -90, reverse, )


# --- Старт ---
set_accel()
while not hub.imu.ready():
    wait(3000)
hub.speaker.beep()
hub.imu.reset_heading(0)

x, y = 0, 1
GOALS = [(10, 5), (0, 1)]
goal_idx = 0

while True:
    tx, ty = GOALS[goal_idx]
    x = go_x(x, tx)
    y = go_y(y, ty)
    goal_idx = 1 - goal_idx