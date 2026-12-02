# Minimal device example for REIDBOTS: Mission K-391.
# It does not follow the line or solve the maze. Teams may replace it and may
# use any programming language supported by their Webots R2025a installation.

from controller import Robot, Motor, PositionSensor, DistanceSensor, Camera, LED
import math
import sys


def center_rgb(camera, channel):
    image = camera.getImage()
    if image is None:
        return float("nan")

    width = camera.getWidth()
    height = camera.getHeight()
    total = 0.0
    count = 0

    for y in range(height // 2 - 2, height // 2 + 2):
        for x in range(width // 2 - 2, width // 2 + 2):
            if channel == 0:
                total += Camera.imageGetRed(image, width, x, y)
            if channel == 1:
                total += Camera.imageGetGreen(image, width, x, y)
            if channel == 2:
                total += Camera.imageGetBlue(image, width, x, y)
            count += 1

    return total / count


def main():
    robot = Robot()
    step = int(robot.getBasicTimeStep())

    left = robot.getDevice("left_wheel_motor")
    right = robot.getDevice("right_wheel_motor")
    left_encoder = robot.getDevice("left_wheel_encoder")
    right_encoder = robot.getDevice("right_wheel_encoder")
    front = robot.getDevice("front_obstacle_sensor")
    led = robot.getDevice("rgb_status_led")
    color_left = robot.getDevice("checkpoint_color_left")
    color_right = robot.getDevice("checkpoint_color_right")

    ir = []
    for i in range(7):
        name = "ir_line_%d" % i
        ir.append(robot.getDevice(name))

    required = [
        left, right, left_encoder, right_encoder, front, led,
        color_left, color_right
    ]
    if any(device is None for device in required):
        print("STARTER ERROR: required device missing", file=sys.stderr)
        return 2

    for i in range(7):
        if ir[i] is None:
            print("STARTER ERROR: ir_line_%d missing" % i, file=sys.stderr)
            return 2

    left.setPosition(float("inf"))
    right.setPosition(float("inf"))
    left.setVelocity(0)
    right.setVelocity(0)

    left_encoder.enable(step)
    right_encoder.enable(step)
    front.enable(step)
    for i in range(7):
        ir[i].enable(step)
    color_left.enable(step)
    color_right.enable(step)

    led.set(0x00ff00)

    motor_smoke = len(sys.argv) > 1 and sys.argv[1] == "--motor-smoke"
    print(
        "STARTER READY: 7 IR, 2 RGB cameras, front sensor, motors, "
        "encoders, LED; motor_smoke=%d" % int(motor_smoke)
    )

    last = -1.0
    while robot.step(step) != -1:
        t = robot.getTime()
        speed = 0.5 if motor_smoke and t >= 0.6 and t < 1.1 else 0.0

        left.setVelocity(speed)
        right.setVelocity(speed)

        if t - last < 0.5:
            continue

        last = t
        print(
            "STARTER SAMPLE t=%.3f encoders=%.4f,%.4f front=%.1f ir="
            % (
                t,
                left_encoder.getValue(),
                right_encoder.getValue(),
                front.getValue(),
            ),
            end="",
        )

        print(",".join("%.0f" % sensor.getValue() for sensor in ir), end="")

        print(
            " left_rgb=%.1f,%.1f,%.1f right_rgb=%.1f,%.1f,%.1f "
            "motors=%.2f,%.2f led=GREEN"
            % (
                center_rgb(color_left, 0),
                center_rgb(color_left, 1),
                center_rgb(color_left, 2),
                center_rgb(color_right, 0),
                center_rgb(color_right, 1),
                center_rgb(color_right, 2),
                speed,
                speed,
            )
        )
        sys.stdout.flush()

    left.setVelocity(0)
    right.setVelocity(0)
    return 0


if __name__ == "__main__":
    sys.exit(main())
