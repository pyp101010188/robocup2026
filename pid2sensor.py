from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor, UltrasonicSensor, ForceSensor
from pybricks.parameters import Button, Color, Direction, Port, Side, Stop
from pybricks.robotics import DriveBase
from pybricks.tools import wait, StopWatch

hub = PrimeHub()
right_motor = Motor(Port.A, Direction.COUNTERCLOCKWISE)
left_motor = Motor(Port.D, Direction.COUNTERCLOCKWISE)
sensor = ColorSensor(Port.F)
left_motor.control.limits(acceleration=1000)
right_motor.control.limits(acceleration=1000)

# Параметры PID
Kp = 3  # Коэффициент пропорциональности
Ki = 0.0  # Коэффициент интеграла
Kd = 0
  # Коэффициент дифференциала

prev_color = sensor.color()
# Начальные значения PID
integral = 0
last_error = 0
returnbot = False

def pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed,returnbot):
    current_angle = hub.imu.heading()
    # Ошибка (отклонение)
    error = target_angle - current_angle
    # Интегральная и дифференциальная составляющие
    integral += error
    derivative = error - last_error
    # Вычисление управляющего воздействия
    pid_value = (Kp * error + Ki * integral + Kd * derivative) * 10
    # Управление двигателями с учетом PID
    if returnbot == False:
        left_motor.run(-base_speed + pid_value)
        right_motor.run(base_speed + pid_value)
        # Обновление последней ошибки
        last_error = error
        wait(10)
        return last_error
    elif returnbot == True: 
        left_motor.run(base_speed + pid_value)
        right_motor.run(-base_speed + pid_value)
        # Обновление последней ошибки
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
        print(hub.imu.heading())
        wait(5)
    left_motor.hold()
    right_motor.hold()

def go_x(x, target_x, Kp, Ki, Kd, integral, last_error, prev_color, base_speed,returnbot):
    if x <= target_x:
        
        target_angle = 0
        turn(target_angle)
        while x != target_x:
            last_error = pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed,returnbot)
            new_color = sensor.color()

            if new_color != prev_color:
                print('Changed')
                print(prev_color)
                if new_color == Color.BLUE and prev_color == Color.WHITE:
                    x += 1
                    print(x)
                    if abs(target_x - x) == 1:
                        base_speed = 300
                    while sensor.color() != Color.RED:
                        last_error = pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed,returnbot)
                    if x == target_x:
                        left_motor.reset_angle(0)
                        right_motor.reset_angle(0)
                        left_angle = left_motor.angle() * -1
                        right_angle = right_motor.angle()
                        while (((left_angle + right_angle) / 2) * ((2 * 3.14 * 28) / 360)) < 25:
                            last_error = pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed,returnbot)
                            left_angle = left_motor.angle() * -1
                            right_angle = right_motor.angle()
                prev_color = new_color
            # Небольшая задержка для стабильной работы
            wait(20)

    else:
        returnbot = False
        target_angle = 180
        turn(target_angle)
        while x != target_x:
            last_error = pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed,returnbot)
            new_color = sensor.color()

            if new_color != prev_color:
                print('Changed')
                print(new_color)
                if new_color == Color.BLUE and prev_color == Color.WHITE:
                    x -= 1
                    print(x)
                    if abs(target_x - x) == 1:
                        base_speed = 300
                    while sensor.color() != Color.RED:
                        last_error = pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed,returnbot)
                    if x == target_x:
                        left_motor.reset_angle(0)
                        right_motor.reset_angle(0)
                        left_angle = left_motor.angle() * -1
                        right_angle = right_motor.angle()
                        while (((left_angle + right_angle) / 2) * ((2 * 3.14 * 28) / 360)) < 25:
                            last_error = pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed,returnbot)
                            left_angle = left_motor.angle() * -1
                            right_angle = right_motor.angle()
                prev_color = new_color

                # Небольшая задержка для стабильной работы
            wait(20)

    left_motor.hold()
    right_motor.hold()
    wait(100)
    left_motor.control.limits(acceleration=1000)
    right_motor.control.limits(acceleration=1000)
    base_speed = 900
    prev_color = Color.RED
    return x


def go_y(y, target_y, Kp, Ki, Kd, integral, last_error, prev_color, base_speed,returnbot):
    if y <= target_y:
        target_angle = -90
        turn(target_angle)
        while y != target_y:
            last_error = pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed,returnbot)
            new_color = sensor.color()


            if new_color != prev_color:
                print(new_color)
                if new_color == Color.BLUE and prev_color == Color.WHITE:
                    y += 1
                    print(y)
                    if abs(target_y - y) == 1:
                        base_speed = 300
                    while sensor.color() != Color.RED:
                        last_error = pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed,returnbot)
                    if y == target_y:
                        left_motor.reset_angle(0)
                        right_motor.reset_angle(0)
                        left_angle = left_motor.angle() * -1
                        right_angle = right_motor.angle()
                    
                        while (((left_angle + right_angle) / 2) * ((2 * 3.14 * 28) / 360)) < 25:
                            last_error = pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed,returnbot)
                            left_angle = left_motor.angle() * -1
                            right_angle = right_motor.angle()
                prev_color = new_color

                # Небольшая задержка для стабильной работы
            wait(20)

    else:
        target_angle = -90
        turn(target_angle)
        returnbot = True
        while y != target_y:
            last_error = pid(
                target_angle, Kp, Ki, Kd, integral, last_error, base_speed,returnbot)
            new_color = sensor.color()
            if new_color != prev_color:
                print('Changed')
                if new_color == Color.BLUE and prev_color == Color.WHITE:
                    y -= 1
                    print(y)
                    if abs(target_y - y) == 1:
                        base_speed = 300
                    while sensor.color() != Color.RED:
                        last_error = pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed,returnbot)
                    if y == target_y:
                        left_motor.reset_angle(0)
                        right_motor.reset_angle(0)
                        left_angle = left_motor.angle() * -1
                        right_angle = right_motor.angle()
                        while (((left_angle + right_angle) / 2) * ((2 * 3.14 * 28) / 360)) < 25:
                            last_error = pid(target_angle, Kp, Ki, Kd, integral, last_error, base_speed,returnbot)
                            left_angle = left_motor.angle() * -1
                            right_angle = right_motor.angle()
                prev_color = new_color

                # Небольшая задержка для стабильной работы
            wait(20)

    left_motor.hold()
    right_motor.hold()
    wait(100)
    left_motor.control.limits(acceleration=1000)
    right_motor.control.limits(acceleration=1000)
    base_speed = 900
    prev_color = Color.RED
    return y

x, y = 0, 1

target_x, target_y = 10, 5

direction = True
# Скорость движения
base_speed = 900  # Базовая скорость, может быть изменена
while not(hub.imu.ready()):
    wait(3000)
hub.speaker.beep()

hub.imu.reset_heading(0)

while True:
    if direction:
        x = go_x(x, target_x, Kp, Ki, Kd, integral, last_error, prev_color, base_speed,returnbot)
        y = go_y(y, target_y, Kp, Ki, Kd, integral, last_error, prev_color, base_speed,returnbot)
        target_x, target_y = 0, 1
        direction = False
    else:

        y = go_y(y, target_y, Kp, Ki, Kd, integral, last_error, prev_color, base_speed,returnbot)
        x = go_x(x, target_x, Kp, Ki, Kd, integral, last_error, prev_color, base_speed,returnbot)
        target_x, target_y = 10, 5
        direction = True