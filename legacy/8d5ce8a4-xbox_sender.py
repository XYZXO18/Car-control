import pygame
import serial
import time

SERIAL_PORT = "COM5"  # transmitter Arduino's port
BAUD_RATE = 115200

# ---- Link timing ----
# Estimated airtime of the 3-byte packet (125 kHz, coding rate 4/5, CRC on).
# Set SPREADING_FACTOR to whatever both modules are configured to.
SPREADING_FACTOR = 9
AIRTIME_BY_SF = {7: 0.031, 8: 0.062, 9: 0.103, 10: 0.207, 11: 0.414}  # seconds
GUARD_S = 0.020
PACKET_INTERVAL = AIRTIME_BY_SF[SPREADING_FACTOR] + GUARD_S
HEARTBEAT_S = max(0.4, PACKET_INTERVAL * 2)  # resend at least this often when idle
REPEATS = 2         # every changed state is sent this many times
BUTTON_COPIES = 3   # a Back/Start press rides in at least this many packets

AXIS_LEFT_STICK_X = 0
AXIS_RIGHT_TRIGGER = 5
AXIS_LEFT_TRIGGER = 4
BUTTON_LB = 4
BUTTON_RB = 5
BUTTON_X = 2   # unverified -- steering speed up
BUTTON_B = 1   # unverified -- steering speed down
BUTTON_Y = 3   # unverified -- actuator speed up
BUTTON_A = 0   # unverified -- actuator speed down
BUTTON_BACK = 6
BUTTON_START = 7

DEADZONE = 0.15
SPEED_STEP = 25
TRIGGER_ENGAGE_THRESHOLD = -0.5
LEVEL_MAX = 7  # 3 bits per speed: 0 = stop, 1-7 = speed

steer_speed = 0       # 0-255, set with X/B
actuator_speed = 100  # 0-255, set with Y/A
prev_x = prev_b = prev_y = prev_a = False


def check4(b0, b1, b2):
    x = b0 ^ (b1 & 0xFC) ^ (b2 & 0xFC)
    return ((x ^ (x >> 4)) ^ 0x0A) & 0x0F


def make_packet(steer_dir, steer_level, a1_dir, a1_level, a2_dir, a2_level, back, start):
    # dir: 1 = right/forward, 0 = left/reverse. level 0 = stop.
    b0 = (0b00 << 6) | (steer_dir << 5) | (steer_level << 2) | (back << 1) | start
    b1 = (0b01 << 6) | (a1_dir << 5) | (a1_level << 2)
    b2 = (0b10 << 6) | (a2_dir << 5) | (a2_level << 2)
    chk = check4(b0, b1, b2)
    b1 |= (chk >> 2) & 0b11
    b2 |= chk & 0b11
    return bytes([b0, b1, b2])


def steer_to_level(axis, steer_speed):
    if abs(axis) < DEADZONE:
        return 0, 0
    deflect = min(1.0, (abs(axis) - DEADZONE) / (1.0 - DEADZONE))
    cap = 1 + round(steer_speed / 255 * (LEVEL_MAX - 1))  # X/B setting = top speed
    level = max(1, round(deflect * cap))
    return (1 if axis > 0 else 0), level


def actuator_level(speed):
    if speed <= 0:
        return 0
    return max(1, round(speed / 255 * LEVEL_MAX))


def main():
    global steer_speed, actuator_speed, prev_x, prev_b, prev_y, prev_a

    pygame.init()
    pygame.joystick.init()
    if pygame.joystick.get_count() == 0:
        print("No controller detected.")
        return
    joystick = pygame.joystick.Joystick(0)
    joystick.init()
    print(f"Controller connected: {joystick.get_name()}")

    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
    time.sleep(2)  # let the Arduino reset after the serial connect
    print(f"Connected to transmitter on {SERIAL_PORT}. "
          f"Packet interval {PACKET_INTERVAL * 1000:.0f} ms, heartbeat {HEARTBEAT_S:.2f} s")

    desired = None      # newest state we want the robot to have
    repeats_left = 0    # copies of `desired` still owed
    last_send = 0.0
    left6 = 0           # packets Back must still ride in after release
    left7 = 0           # same for Start

    try:
        while True:
            pygame.event.pump()

            x_p, b_p = joystick.get_button(BUTTON_X), joystick.get_button(BUTTON_B)
            y_p, a_p = joystick.get_button(BUTTON_Y), joystick.get_button(BUTTON_A)
            if x_p and not prev_x:
                steer_speed = min(255, steer_speed + SPEED_STEP)
                print(f"Steering speed -> {steer_speed}")
            if b_p and not prev_b:
                steer_speed = max(0, steer_speed - SPEED_STEP)
                print(f"Steering speed -> {steer_speed}")
            if y_p and not prev_y:
                actuator_speed = min(255, actuator_speed + SPEED_STEP)
                print(f"Actuator speed -> {actuator_speed}")
            if a_p and not prev_a:
                actuator_speed = max(0, actuator_speed - SPEED_STEP)
                print(f"Actuator speed -> {actuator_speed}")
            prev_x, prev_b, prev_y, prev_a = x_p, b_p, y_p, a_p

            st_dir, st_level = steer_to_level(joystick.get_axis(AXIS_LEFT_STICK_X), steer_speed)

            lvl = actuator_level(actuator_speed)
            rt_on = joystick.get_axis(AXIS_RIGHT_TRIGGER) > TRIGGER_ENGAGE_THRESHOLD
            lt_on = joystick.get_axis(AXIS_LEFT_TRIGGER) > TRIGGER_ENGAGE_THRESHOLD
            rb = joystick.get_button(BUTTON_RB)
            lb = joystick.get_button(BUTTON_LB)

            if rt_on:
                a1_dir, a1_level = 1, lvl
            elif rb:
                a1_dir, a1_level = 0, lvl
            else:
                a1_dir, a1_level = 0, 0

            if lt_on:
                a2_dir, a2_level = 1, lvl
            elif lb:
                a2_dir, a2_level = 0, lvl
            else:
                a2_dir, a2_level = 0, 0

            held6 = joystick.get_button(BUTTON_BACK)
            held7 = joystick.get_button(BUTTON_START)
            if held6:
                left6 = BUTTON_COPIES
            if held7:
                left7 = BUTTON_COPIES
            back = 1 if left6 > 0 else 0
            start = 1 if left7 > 0 else 0

            packet = make_packet(st_dir, st_level, a1_dir, a1_level, a2_dir, a2_level, back, start)
            if packet != desired:
                desired = packet
                repeats_left = REPEATS

            now = time.time()
            force = (left6 > 0 and not held6) or (left7 > 0 and not held7)
            if now - last_send >= PACKET_INTERVAL and (
                repeats_left > 0 or force or now - last_send >= HEARTBEAT_S
            ):
                ser.write(desired)
                last_send = now
                if repeats_left > 0:
                    repeats_left -= 1
                if left6 > 0 and not held6:
                    left6 -= 1
                if left7 > 0 and not held7:
                    left7 -= 1

            time.sleep(0.005)
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        stop = make_packet(0, 0, 0, 0, 0, 0, 0, 0)
        for _ in range(3):
            ser.write(stop)
            time.sleep(PACKET_INTERVAL)
        ser.close()
        pygame.quit()


if __name__ == "__main__":
    main()
