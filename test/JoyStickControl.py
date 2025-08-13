import pygame
import time
import smbus2

# --- I2C設定 ---
I2C_BUS = 1
DEVICE_ADDRESS = 0x40

PWM_ENABLE      = 0x00
STEERING_PWM    = 0x08
STEERING_ENABLE = 0x09
ESC_PWM         = 0x0C
ESC_ENABLE      = 0x0D
CLOCK_SETTING   = 0xFE

# smbus2オブジェクトの作成
try:
    bus = smbus2.SMBus(I2C_BUS)
    bus.write_byte_data(DEVICE_ADDRESS, CLOCK_SETTING,   0x6A)
    bus.write_byte_data(DEVICE_ADDRESS, STEERING_PWM,    0x40)
    bus.write_byte_data(DEVICE_ADDRESS, STEERING_ENABLE, 0x01)
    bus.write_byte_data(DEVICE_ADDRESS, ESC_PWM,         0x62)
    bus.write_byte_data(DEVICE_ADDRESS, ESC_ENABLE,      0x01)
    bus.write_byte_data(DEVICE_ADDRESS, PWM_ENABLE,      0x01)
except FileNotFoundError:
    exit()

def set_esc(speed):
    if speed > 0:
        pwm = int(0x60 - 0x50 * speed / 100)
    elif speed < 0:
        pwm = int(0x80 - 0x50 * speed / 100)
    else:
        pwm = 0x62
    bus.write_byte_data(DEVICE_ADDRESS, ESC_PWM, pwm)

def set_servo_angle(angle):
    if angle > 0:
        pwm = int(0x40 + 0x40 * angle / 100)
    elif angle < 0:
        pwm = int(0x40 + 0x40 * angle / 100)
    else:
        pwm = 0x40
    bus.write_byte_data(DEVICE_ADDRESS, STEERING_PWM, pwm)

# --- pygame初期化 ---
pygame.init()
pygame.joystick.init()

try:
    joystick = pygame.joystick.Joystick(0)
    joystick.init()
    print(f"Connected to joystick: {joystick.get_name()}")

    x_flag = False
    y_flag = False
    while True:
        pygame.event.pump()  # イベント更新

        # 左スティック Y軸（通常 axis 1）
        y_axis = joystick.get_axis(1)
        speed = -y_axis * 100  # 上が負、下が正
        if abs(speed) < 10:
            set_esc(0)
            if x_flag == False:
                x_flag = True
                print(f"Motor Speed: 0.00%")
        else:
            set_esc(speed)
            print(f"Motor Speed: {speed:.2f}%")
            x_flag = False

        # 右スティック X軸（通常 axis 2）
        x_axis = joystick.get_axis(2)
        steering = x_axis * 100
        if abs(steering) > 10:
            set_servo_angle(steering)
            print(f"Steering: {steering:.2f}%")
            y_flag = False
        else:
            if y_flag == False:
                y_flag = True
                set_servo_angle(0)
                print(f"Steering: 0.00%")

        time.sleep(0.05)

except pygame.error:
    print("Error: Joystick not found or not initialized.")
except KeyboardInterrupt:
    print("Exiting program.")
finally:
    bus.write_byte_data(DEVICE_ADDRESS, STEERING_PWM, 0x40)
    bus.write_byte_data(DEVICE_ADDRESS, ESC_PWM, 0x62)
    pygame.quit()
