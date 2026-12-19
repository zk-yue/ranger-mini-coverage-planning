"""Generate the wheel vector diagrams using the simulator geometry."""

from math import cos, pi, sin

from art import AMBER, BG, MINT, MUTED, WHITE, Canvas, save

from ranger_sim.model import TRACK, WHEEL_RADIUS, WHEELBASE, wheel_commands


def steering():
    frames = []
    # The body frame follows the base. Arrows show each wheel's contact velocity.
    cases = [("FORWARD", (0.45, 0, 0)), ("LATERAL", (0, 0.45, 0)), ("PIVOT", (0, 0, 1.8))]
    for mode, velocity in cases:
        commands = list(wheel_commands(*velocity))
        for step in range(24):
            c = Canvas()
            c.header("01", "Wheel kinematics", mode)
            for x in range(40, 620, 28):
                for y in range(68, 353, 28):
                    c.dot(x, y, 1, "#2B4962")
            x0, y0 = 320, 210
            c.box(199, 145, 242, 130, "#38546A", 23, "#8AA8BB")
            c.box(209, 154, 222, 112, "#203B52", 17)
            for i in range(5):
                c.line([(241 + i * 7, 180), (241 + i * 7, 240)], MUTED, 2)
            c.dot(x0, y0, 30, BG, MUTED, 2)
            c.dot(x0, y0, 23, "#2D4B60", MINT, 3)
            c.arrow(374, y0, 0, 31, AMBER, 4)
            for i, (angle, speed) in enumerate(commands):
                x = x0 + (1 if i < 2 else -1) * WHEELBASE * 240
                y = y0 + (-1 if i % 2 == 0 else 1) * TRACK * 240

                def local(u, v, x=x, y=y, angle=angle):
                    return x + u * cos(angle) + v * sin(angle), y - u * sin(angle) + v * cos(angle)

                side = [local(u, v) for u, v in [(-33, -15), (33, -15), (33, 15), (-33, 15)]]
                c.poly(side, "#07101D")
                c.line([*side, side[0]], WHITE, 2)
                for j in range(7):
                    u = (j * 9 - speed * step * 1.2) % 63 - 31
                    c.line([local(u, -12), local(u, 12)], "#537185", 3)
                c.dot(x, y, 5, MINT)
                c.arrow(
                    x,
                    y,
                    angle if speed > 0 else angle + pi,
                    64 * abs(speed) * WHEEL_RADIUS / 0.45,
                    MINT,
                    4,
                )
            c.footer(
                (MINT, "Wheel velocity"),
                (AMBER, "Chassis front"),
                (len(frames) + 1) / (24 * len(cases)),
            )
            frames.append(c.finish())
    save("steering", frames, 90, 0)


if __name__ == "__main__":
    steering()
