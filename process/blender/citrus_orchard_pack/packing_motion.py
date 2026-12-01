"""Motion of three fruits on a continuously driven belt and into an indexed carton."""

from dataclasses import dataclass, field
from math import copysign, hypot, pi, sin, sqrt


FPS = 20
RADIUS = (.022, .0205, .0215)
BELT_SPEED = .142
FRUIT_SPEED = .102
BELT_TOP = .070
BELT_HALF_WIDTH = .105
ROLLERS = (-.139, .122)
ROLLER_RADIUS = .015
GUIDE = ((-.148, .106), (-.033, .106), (.057, .030), (.151, .030))
REAR_STOP = .063
FRONT_STOP = .111
STOP_HALF_THICKNESS = .0026
STOP_TIP_HEIGHT = .104
CHUTE_START = .127
CHUTE_TIP = .152
CHUTE_HEIGHT = .063
PACK_X = .177
PACK_PITCH = .061
POCKET_FLOOR = .058
HANDOFF_DURATION = .53


def seconds(frame):
    return (frame - 1) / FPS


def smooth(value):
    t = min(1., max(0., value))
    return t * t * (3. - 2. * t)


@dataclass
class Movement:
    start_value: float
    segments: list = field(default_factory=list)

    def at(self, time):
        for start, end, before, after in reversed(self.segments):
            if time >= start:
                return before + (after - before) * smooth((time - start) / (end - start))
        return self.start_value

    def move(self, start, duration, target):
        before = self.at(start)
        self.segments.append((start, start + duration, before, target))
        return start + duration


@dataclass
class Landing:
    frame: float
    x: float
    y: float
    vx: float


@dataclass
class Fruit:
    number: int
    radius: float
    landing: Landing
    x: float
    y: float
    vx: float
    stage: str = "belt"
    handoff: tuple | None = None
    pocket: int | None = None

    def xyz(self, time, shuttle):
        if self.stage == "packed":
            return PACK_X, (self.pocket - 1) * PACK_PITCH + shuttle.at(time), POCKET_FLOOR + self.radius
        if self.stage == "chute":
            start, begin_x, begin_y = self.handoff
            t = min(1., (time - start) / HANDOFF_DURATION)
            # Preserve the incoming speed and ease to a stop in the pocket.
            fraction = smooth(t) + 1.22 * t * (t - 1.) ** 2
            x = begin_x + (PACK_X - begin_x) * fraction
            y = begin_y * (1. - smooth((x - begin_x) / .012))
            z = BELT_TOP + (CHUTE_HEIGHT - BELT_TOP) * min(1., (x - CHUTE_START) / (CHUTE_TIP - CHUTE_START))
            z += (POCKET_FLOOR - CHUTE_HEIGHT) * smooth((x - CHUTE_TIP) / .011)
            return x, y, z + self.radius
        settle = max(0., min(1., (time - seconds(self.landing.frame)) / .155))
        bounce = .0045 * sin(pi * settle) * (1. - settle)
        return self.x, self.y, BELT_TOP + self.radius + bounce


def guide_limit(x, radius):
    """Centre clearance against the wide guides, inclined guides and throat."""
    wide, narrow = GUIDE[1:3]
    slope = (narrow[1] - wide[1]) / (narrow[0] - wide[0])
    funnel = wide[1] + slope * (x - wide[0]) - radius * hypot(1., slope)
    if funnel >= wide[1] - radius:
        return wide[1] - radius, 0.
    if funnel <= narrow[1] - radius:
        return narrow[1] - radius, 0.
    return funnel, slope


def stop_reach(radius):
    # Each paddle reaches only into the upper flank. It can close between two touching fruits.
    rise = STOP_TIP_HEIGHT - BELT_TOP - radius
    return sqrt(max(0., radius ** 2 - rise ** 2))


def solve_belt(active, released, front_open, rear_open, dt):
    for fruit in active:
        fruit.vx += (FRUIT_SPEED - fruit.vx) * min(1., dt * 11.)
        fruit.x += fruit.vx * dt
        fruit.y *= 1. - dt * smooth((fruit.x - .066) / .050) * 7.0
    for iteration in range(14):
        for first, a in enumerate(active):
            for b in active[first + 1:]:
                dx, dy = b.x - a.x, b.y - a.y
                gap = hypot(dx, dy)
                contact = a.radius + b.radius + .0006
                if 1e-9 < gap < contact:
                    correction = (contact - gap) * .5 / gap
                    a.x -= dx * correction
                    a.y -= dy * correction
                    b.x += dx * correction
                    b.y += dy * correction
        for fruit in active:
            limit, slope = guide_limit(fruit.x, fruit.radius)
            penetration = abs(fruit.y) - limit
            if penetration > 0.:
                normal_shift = penetration / (1. + slope ** 2)
                fruit.x += slope * normal_shift
                fruit.y -= copysign(normal_shift, fruit.y)
            reach = stop_reach(fruit.radius)
            if fruit is not released and not rear_open:
                fruit.x = min(fruit.x, REAR_STOP - STOP_HALF_THICKNESS - reach)
            if fruit is not released or not front_open:
                fruit.x = min(fruit.x, FRONT_STOP - STOP_HALF_THICKNESS - reach)


def simulate(landings):
    rear = Movement(1.)
    front = Movement(0.)
    tray = Movement(0.)
    lid = Movement(0.)
    lid.move(seconds(615), .56, 1.)
    tray.move(seconds(623), .48, PACK_PITCH)
    tray_ready = seconds(623) + .48
    fruits = {}
    rows = {}
    events = []
    order = []
    lead = None
    phase = "feed"
    phase_end = 0.
    depart = None
    substeps = 12
    first_frame = int(min(landing.frame for landing in landings))
    dt = 1. / (FPS * substeps)

    for tick in range((first_frame - 1) * substeps, (900 - 1) * substeps):
        time = tick * dt
        for number, landing in enumerate(landings):
            if number not in fruits and time >= seconds(landing.frame) - 1e-9:
                initial_x = landing.x + landing.vx * (time - seconds(landing.frame) - dt)
                fruits[number] = Fruit(number, RADIUS[number], landing, initial_x, landing.y, landing.vx)

        active = [fruit for fruit in fruits.values() if fruit.stage == "belt"]
        front_open = phase == "pass"
        rear_open = phase in ("feed", "release_rear") and rear.at(time) > .89
        solve_belt(active, lead, front_open, rear_open, dt)

        if phase == "feed" and active and time >= tray_ready:
            nearest = max(active, key=lambda fruit: fruit.x + stop_reach(fruit.radius))
            if nearest.x + stop_reach(nearest.radius) >= FRONT_STOP - STOP_HALF_THICKNESS - .00015:
                lead = nearest
                phase, phase_end = "retain", rear.move(time, .17, 0.)
                events.append(("meter", lead.number, time))
        elif phase == "retain" and time >= phase_end:
            phase, phase_end = "open_front", front.move(time, .17, 1.)
        elif phase == "open_front" and time >= phase_end:
            phase = "pass"
            events.append(("release", lead.number, time))
        elif phase == "pass" and lead.stage == "belt" and lead.x >= CHUTE_START:
            lead.stage = "chute"
            lead.handoff = (time, lead.x, lead.y)
            lead.pocket = len(order)
            order.append(lead.number)
            events.append(("chute", lead.number, time))
        elif phase == "pass" and lead.stage == "chute" and lead.xyz(time, tray)[0] > FRONT_STOP + lead.radius + .004:
            phase, phase_end = "close_front", front.move(time, .16, 0.)
        elif phase == "close_front" and time >= phase_end:
            phase, phase_end = "release_rear", rear.move(time, .16, 1.)
        elif phase == "release_rear" and time >= phase_end:
            lead = None
            phase = "feed"

        for fruit in fruits.values():
            if fruit.stage != "chute" or time + 1e-9 < fruit.handoff[0] + HANDOFF_DURATION:
                continue
            fruit.stage = "packed"
            events.append(("packed", fruit.number, time))
            if fruit.pocket < 2:
                next_offset = -fruit.pocket * PACK_PITCH
                tray_ready = tray.move(time + .10, .39, next_offset)
            else:
                tray_ready = tray.move(time + .13, .42, 0.)
                closed = lid.move(tray_ready + .12, .64, 0.)
                depart = round((closed + .52) * FPS) + 1

        if tick % substeps == 0:
            frame = tick // substeps + 1
            rows[frame] = {
                fruit.number: (fruit.xyz(time, tray), fruit.stage, fruit.pocket)
                for fruit in fruits.values()
            }
            if depart and frame >= depart + 1:
                break

    assert depart is not None, f"Packaging did not complete: {events}"
    assert sorted(order) == [0, 1, 2]
    return rows, {"rear": rear, "front": front, "tray": tray, "lid": lid}, events, order, depart
