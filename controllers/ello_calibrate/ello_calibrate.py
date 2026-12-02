# eLLo calibration tool — REIDBOTS Mission K-391.
#
# The motors stay OFF. Once per second this prints the AVERAGE of every
# sensor over that second, so you can see what each surface "looks like"
# to the robot.
#
# How to use it in Webots:
#   1. Set the robot's `controller` field to `ello_calibrate`, press Play.
#   2. Pause, move the robot onto a surface (line, ground, a colour square,
#      in front of a rock...) by editing its `translation` field in the
#      scene tree, then press Play again.
#   3. Read the CALIB lines in the console and write the numbers down.
#
# This is a measuring tool only. It is not part of the final solution.

from controller import Robot, Camera

WINDOW = 1.0   # seconds to average over before each print


def patch_rgb(camera):
    """Mean (R, G, B) of the central 8x8 pixels of a 32x32 floor camera."""
    img = camera.getImage()
    if img is None:
        return None
    w, h = camera.getWidth(), camera.getHeight()
    r = g = b = n = 0
    for y in range(h // 2 - 4, h // 2 + 4):
        for x in range(w // 2 - 4, w // 2 + 4):
            r += Camera.imageGetRed(img, w, x, y)
            g += Camera.imageGetGreen(img, w, x, y)
            b += Camera.imageGetBlue(img, w, x, y)
            n += 1
    return (r / n, g / n, b / n)


def main():
    robot = Robot()
    dt = int(robot.getBasicTimeStep())
    dev = robot.getDevice

    for name in ("left_wheel_motor", "right_wheel_motor"):
        m = dev(name)
        m.setPosition(float("inf"))
        m.setVelocity(0.0)          # motors off: we only measure

    ir = [dev("ir_line_%d" % i) for i in range(7)]
    front = dev("front_obstacle_sensor")
    cam_l = dev("checkpoint_color_left")
    cam_r = dev("checkpoint_color_right")
    for s in ir + [front, cam_l, cam_r]:
        s.enable(dt)
    dev("rgb_status_led").set(0x00ff00)

    # running sums for the current window
    def empty():
        return {"n": 0, "ir": [0.0] * 7, "ir_min": [1e9] * 7, "ir_max": [-1e9] * 7,
                "front": 0.0, "L": [0.0] * 3, "R": [0.0] * 3}

    acc = empty()
    window_start = 0.0
    print("CALIB READY - motors off, printing 1 s averages")

    while robot.step(dt) != -1:
        t = robot.getTime()
        vals = [s.getValue() for s in ir]
        lrgb, rrgb = patch_rgb(cam_l), patch_rgb(cam_r)
        if lrgb is None or rrgb is None:
            continue

        acc["n"] += 1
        for i, v in enumerate(vals):
            acc["ir"][i] += v
            acc["ir_min"][i] = min(acc["ir_min"][i], v)
            acc["ir_max"][i] = max(acc["ir_max"][i], v)
        acc["front"] += front.getValue()
        for c in range(3):
            acc["L"][c] += lrgb[c]
            acc["R"][c] += rrgb[c]

        if t - window_start >= WINDOW:
            n = acc["n"]
            ir_avg = [x / n for x in acc["ir"]]
            noise = max(mx - mn for mx, mn in zip(acc["ir_max"], acc["ir_min"]))
            print("CALIB t=%.0f ir=%s (noise +-%.0f) front=%.0f L=%s R=%s" % (
                t,
                ",".join("%.0f" % v for v in ir_avg),
                noise / 2,
                acc["front"] / n,
                ",".join("%.0f" % (x / n) for x in acc["L"]),
                ",".join("%.0f" % (x / n) for x in acc["R"])))
            acc = empty()
            window_start = t


if __name__ == "__main__":
    main()
