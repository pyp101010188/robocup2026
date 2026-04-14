from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor
from pybricks.parameters import Button, Color, Direction, Port, Side, Stop
from pybricks.robotics import DriveBase
from pybricks.tools import wait, StopWatch

hub = PrimeHub()
right_motor = Motor(Port.A, Direction.COUNTERCLOCKWISE)
left_motor = Motor(Port.D, Direction.COUNTERCLOCKWISE)
sensor_left = ColorSensor(Port.E)
sensor_right = ColorSensor(Port.F)

left_motor.control.limits(acceleration=1000)
right_motor.control.limits(acceleration=1000)

# Параметры PID
Kp = 3
Ki = 0.0
Kd = 0

# Начальные значения PID
integral = 0
last_error = 0
returnbot = False


def pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed, returnbot):
    current_angle = hub.imu.heading()
    error = target_angle - current_angle
    integral += error
    derivative = error - last_error
    pid_value = (Kp * error + Ki * integral + Kd * derivative) * 10
    if not returnbot:
        left_motor.run(-base_speed + pid_value)
        right_motor.run(base_speed + pid_value)
    else:
        left_motor.run(base_speed + pid_value)
        right_motor.run(-base_speed + pid_value)
    last_error = error
    wait(10)
    return last_error


def turn(target_angle):
    if target_angle >= hub.imu.heading():
        power = 150
    else:
        power = -150
    while abs(hub.imu.heading() - target_angle) > 1:
        left_motor.run(power)
        right_motor.run(power)
        wait(5)
    left_motor.hold()
    right_motor.hold()


def align_center(target_angle, Kp, Ki, Kd, integral, last_error, returnbot):
    align_speed = 200
    while True:
        left_color = sensor_left.color()
        right_color = sensor_right.color()

        if left_color == Color.RED and right_color == Color.RED:
            left_motor.hold()
            right_motor.hold()
            print("Aligned on RED")
            break

        current_angle = hub.imu.heading()
        error = target_angle - current_angle
        integral += error
        derivative = error - last_error
        pid_value = (Kp * error + Ki * integral + Kd * derivative) * 10
        last_error = error

        if left_color == Color.RED:
            left_motor.hold()
            if not returnbot:
                right_motor.run(align_speed + pid_value)
            else:
                right_motor.run(-align_speed + pid_value)
        elif right_color == Color.RED:
            right_motor.hold()
            if not returnbot:
                left_motor.run(-(align_speed + pid_value))
            else:
                left_motor.run(align_speed + pid_value)
        else:
            if not returnbot:
                left_motor.run(-align_speed + pid_value)
                right_motor.run(align_speed + pid_value)
            else:
                left_motor.run(align_speed + pid_value)
                right_motor.run(-align_speed + pid_value)

        wait(10)

    return last_error


def go_x(x, target_x, Kp, Ki, Kd, integral, last_error, base_speed, returnbot):
    if x == target_x:
        return x

    if x < target_x:
        target_angle = 0
        returnbot = False
    else:
        target_angle = 180
        returnbot = False

    turn(target_angle)
    prev_left = sensor_left.color()
    prev_right = sensor_right.color()

    while x != target_x:
        last_error = pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed, returnbot)

        new_left = sensor_left.color()
        new_right = sensor_right.color()

        # Обнаруживаем переход WHITE -> BLUE (въезд в рамку новой клетки)
        entered_blue = False
        if (new_left == Color.BLUE and prev_left == Color.WHITE):
            entered_blue = True
        if (new_right == Color.BLUE and prev_right == Color.WHITE):
            entered_blue = True

        if entered_blue:
            if x < target_x:
                x += 1
            else:
                x -= 1
            print("X now:", x)

            # Замедляемся перед финальной клеткой
            if abs(target_x - x) == 0:
                base_speed = 300

            # Ждём RED хотя бы на одном датчике
            while sensor_left.color() != Color.RED and sensor_right.color() != Color.RED:
                last_error = pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed, returnbot)
                wait(5)

            # Выравниваем по центру
            last_error = align_center(target_angle, Kp, Ki, Kd, integral, last_error, returnbot)

        prev_left = new_left
        prev_right = new_right
        wait(20)

    left_motor.hold()
    right_motor.hold()
    wait(100)
    left_motor.control.limits(acceleration=1000)
    right_motor.control.limits(acceleration=1000)
    base_speed = 900
    return x


def go_y(y, target_y, Kp, Ki, Kd, integral, last_error, base_speed, returnbot):
    if y == target_y:
        return y

    if y < target_y:
        target_angle = -90
        returnbot = False
    else:
        target_angle = -90
        returnbot = True

    turn(target_angle)
    prev_left = sensor_left.color()
    prev_right = sensor_right.color()

    while y != target_y:
        last_error = pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed, returnbot)

        new_left = sensor_left.color()
        new_right = sensor_right.color()

        # Обнаруживаем переход WHITE -> BLUE
        entered_blue = False
        if (new_left == Color.BLUE and prev_left == Color.WHITE):
            entered_blue = True
        if (new_right == Color.BLUE and prev_right == Color.WHITE):
            entered_blue = True

        if entered_blue:
            if y < target_y:
                y += 1
            else:
                y -= 1
            print("Y now:", y)

            if abs(target_y - y) == 0:
                base_speed = 300

            # Ждём RED хотя бы на одном датчике
            while sensor_left.color() != Color.RED and sensor_right.color() != Color.RED:
                last_error = pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed, returnbot)
                wait(5)

            # Выравниваем по центру
            last_error = align_center(target_angle, Kp, Ki, Kd, integral, last_error, returnbot)

        prev_left = new_left
        prev_right = new_right
        wait(20)

    left_motor.hold()
    right_motor.hold()
    wait(100)
    left_motor.control.limits(acceleration=1000)
    right_motor.control.limits(acceleration=1000)
    base_speed = 900
    return y

x, y = 0, 1
target_x, target_y = 10, 5
direction = True
base_speed = 900

# Ждём готовности IMU
while not hub.imu.ready():
    wait(3000)
hub.speaker.beep()
hub.imu.reset_heading(0)

while True:
    if direction:
        x = go_x(x, target_x, Kp, Ki, Kd, integral, last_error, base_speed, returnbot)
        y = go_y(y, target_y, Kp, Ki, Kd, integral, last_error, base_speed, returnbot)
        target_x, target_y = 0, 1
        direction = False
    else:
        y = go_y(y, target_y, Kp, Ki, Kd, integral, last_error, base_speed, returnbot)
        x = go_x(x, target_x, Kp, Ki, Kd, integral, last_error, base_speed, returnbot)
        target_x, target_y = 10, 5
        direction = True