"""ROVER LAB | python3 twin.py [--check]  (viewer requires pygame)"""
import math
import random
import sys

DT = .01
TRACK = 146
RADIUS = 15
CPR = 391  # Right wheel measured; same effective scale assumed on left.
MM_PER_TICK = 2 * math.pi * RADIUS / CPR
OFFSET = 130
CELL = 350
SENSORS = [(OFFSET - 12 * (y / 51) ** 2, y)
           for y in [-51 + i * 102 / 15 for i in range(16)]]
# ARC depth, line width, finish size and acceleration are provisional.
LINE = 20
GOAL = 120


def make_maze(seed):
    rng = random.Random(seed)
    start = (0, 0)
    root = (1, 0)
    stack = [root]
    seen = {start, root}
    edges = [(start, root)]
    leaves = []
    while stack:
        x, y = stack[-1]
        options = [(x + dx, y + dy) for dx, dy in
                   [(1, 0), (0, 1), (-1, 0), (0, -1)]]
        options = [p for p in options if 0 <= p[0] < 5 and
                   0 <= p[1] < 4 and p not in seen]
        if options:
            p = rng.choice(options)
            seen.add(p)
            edges.append((stack[-1], p))
            stack.append(p)
        else:
            stack.pop()
    for p in seen - {start}:
        if sum(p in edge for edge in edges) == 1:
            leaves.append(p)
    goal = rng.choice(sorted(leaves))
    return edges, goal


class World:
    def __init__(self, seed):
        self.edges, self.goal = make_maze(seed)
        self.strips = []
        for a, b in self.edges:
            self.strips.append((min(a[0], b[0])*CELL-LINE/2,
                                max(a[0], b[0])*CELL+LINE/2,
                                min(a[1], b[1])*CELL-LINE/2,
                                max(a[1], b[1])*CELL+LINE/2))
        gx, gy = (k*CELL for k in self.goal)
        self.strips.append((gx-GOAL/2, gx+GOAL/2, gy-GOAL/2, gy+GOAL/2))
        self.x = self.y = self.angle = 0.
        self.speed = [0., 0.]
        self.distance = [0., 0.]

    def point(self, x, y):
        c, s = math.cos(self.angle), math.sin(self.angle)
        return self.x + c*x-s*y, self.y+s*x+c*y

    def observe(self):
        bits = []
        for x, y in SENSORS:
            px, py = self.point(x, y)
            bits.append(any(l <= px <= r and b <= py <= t
                            for l, r, b, t in self.strips))
        return bits, [round(d/MM_PER_TICK) for d in self.distance]

    def move(self, targets):
        for i, target in enumerate(targets):
            v = self.speed[i]
            self.speed[i] += max(-1000*DT, min(1000*DT, target-v))
            self.distance[i] += self.speed[i]*DT
        left, right = self.speed
        yaw = (right-left)/TRACK*DT
        step = (left+right)*DT/2
        self.x += step*math.cos(self.angle+yaw/2)
        self.y += step*math.sin(self.angle+yaw/2)
        self.angle += yaw


class Driver:
    """Only input is an array scan and signed encoder counts."""
    def __init__(self, route=None):
        self.mode = 'follow'
        self.route = route
        self.index = 0
        self.path = []
        self.origin = 0
        self.wings = [False, False]
        self.wide = None
        self.decision = ''
        self.trace = []

    def update(self, bits, counts):
        left, right = [n*MM_PER_TICK for n in counts]
        dist = (left+right)/2
        diff = right-left
        if self.mode in ('finished', 'route mismatch'):
            return (0, 0)
        if self.mode == 'turn':
            error = self.turn_target-diff
            v = max(-100, min(100, 4*error))
            if abs(error) < .35:
                self.mode = 'follow'
            return -v, v
        if self.mode == 'center':
            error = self.center_target-dist
            if error > .5:
                v = min(90, max(2, 4*error))
                return v, v
            if self.route is None:
                turn = next(k for k in 'RSLB' if k in self.options)
                self.path.append(turn)
                while len(self.path) >= 3 and self.path[-2] == 'B':
                    angle = sum('SRBL'.index(t) for t in self.path[-3:]) % 4
                    self.path[-3:] = ['SRBL'[angle]]
            elif self.index < len(self.route) and self.route[self.index] in self.options:
                turn = self.route[self.index]
                self.index += 1
            else:
                self.mode = 'route mismatch'
                return 0, 0
            self.trace.append(turn)
            self.decision = turn
            self.mode = 'turn'
            self.turn_target = diff + TRACK*{'R':-math.pi/2, 'L':math.pi/2,
                                              'B':math.pi, 'S':0}[turn]
            return 0, 0
        if self.mode == 'follow':
            if bits[0] or bits[-1] or not any(bits):
                self.mode = 'scan'
                self.origin = dist
                self.wings = [False, False]
                self.wide = None
            else:
                active = [y for (_, y), on in zip(SENSORS, bits) if on]
                correction = 1.8*sum(active)/len(active)
                v = 200 if self.route is None else 280
                return v-correction, v+correction
        if all(bits):
            if self.wide is None:
                self.wide = dist
            if dist-self.wide > 32:
                self.mode = ('finished' if self.route is None or self.index == len(self.route)
                             else 'route mismatch')
                return 0, 0
        else:
            self.wide = None
        self.wings[0] |= bits[0]
        self.wings[1] |= bits[-1]
        if dist-self.origin >= 55:
            self.options = {'B'}
            if self.wings[0]:
                self.options.add('R')
            if self.wings[1]:
                self.options.add('L')
            if any(bits[5:11]):
                self.options.add('S')
            # Outer arc leads into crossbar ~2 mm after central sensor
            # reaches its centre. At a dead end the central sensor loses
            # the stripe one half-width beyond its centre.
            self.center_target = self.origin + OFFSET - (2 if any(self.wings) else LINE/2)
            self.mode = 'center'
        return 90, 90


class Run:
    def __init__(self, seed, route=None):
        self.world = World(seed)
        self.driver = Driver(route)
        self.time = 0.
        self.trail = []
        self.bits = [False]*16

    def tick(self):
        self.bits, counts = self.world.observe()
        self.world.move(self.driver.update(self.bits, counts))
        if round(self.time/DT) % 12 == 0:
            self.trail.append((self.world.x, self.world.y))
        self.time += DT


def check():
    for seed in range(20):
        route = None
        for phase in range(2):
            run = Run(seed, route)
            for _ in range(80000):
                run.tick()
                if run.driver.mode in ('finished', 'route mismatch'):
                    break
            assert run.driver.mode == 'finished', (seed, phase, run.driver.mode)
            gx, gy = run.world.goal
            sx, sy = run.world.point(OFFSET, 0)
            assert max(abs(sx-gx*CELL), abs(sy-gy*CELL)) <= GOAL/2
            route = run.driver.path[:]
    print('20 seeds: exploration and replay reached the physical finish marker.')


def view():
    import pygame as pg
    pg.init()
    screen = pg.display.set_mode((1030, 760))
    pg.display.set_caption('ROVER LAB | Maze twin')
    font = pg.font.Font(None, 26)
    clock = pg.time.Clock()
    seed, rate, paused, saved = 0, 1, False, None
    run = Run(seed)

    def pixel(p):
        return round(100+p[0]*.54), round(665-p[1]*.54)

    while True:
        for event in pg.event.get():
            if event.type == pg.QUIT:
                pg.quit()
                return
            if event.type == pg.KEYDOWN:
                if event.key == pg.K_SPACE:
                    paused = not paused
                elif event.key == pg.K_n:
                    seed += 1
                    saved, run = None, Run(seed)
                elif event.key == pg.K_r:
                    run = Run(seed)
                    saved = None
                elif event.key == pg.K_p and saved is not None:
                    run = Run(seed, saved)
                elif event.key == pg.K_f:
                    rate = {1:4, 4:12, 12:1}[rate]
        if not paused:
            for _ in range(2*rate):
                if run.driver.mode in ('finished', 'route mismatch'):
                    break
                run.tick()
            if run.driver.mode == 'finished' and run.driver.route is None:
                saved = run.driver.path[:]
        w = run.world
        screen.fill('#101923')
        for l, r, b, t in w.strips:
            pg.draw.rect(screen, '#deded2', (*pixel((l,t)), round((r-l)*.54), round((t-b)*.54)))
        if len(run.trail)>1:
            pg.draw.lines(screen, '#229a93', False, list(map(pixel, run.trail)), 2)
        def body_rect(x1, x2, y1, y2, color):
            pg.draw.polygon(screen, color, [pixel(w.point(x,y)) for x,y in
                            [(x1,y1),(x2,y1),(x2,y2),(x1,y2)]])
        body_rect(-22,151,-51,51,'#465d74')
        for side in [-73,73]:
            body_rect(-15,15,side-1.5,side+1.5,'#ffbb64')
        pg.draw.circle(screen,'#adc1ce',pixel(w.point(92,0)),3)
        for pos,on in zip(SENSORS, run.bits):
            pg.draw.circle(screen,'#72ffe2' if on else '#192f41', pixel(w.point(*pos)),2)
        phase = 'Explore' if run.driver.route is None else 'Replay'
        for i, line in enumerate([
            f'ROVER LAB   |   Maze {seed}   |   {phase}   |   {run.driver.mode}   |   {run.time:.1f} s   |   {rate}x',
            'Space  pause     F  speed     N  new maze     R  restart     P  replay learned route',
            'Recent decisions   '+' '.join(run.driver.trace[-25:]),
            'Simplified route   '+' '.join((saved if saved is not None else run.driver.path)[-35:])]):
            screen.blit(font.render(line, True, '#dae9ef'), (20, 8+i*23 if i<2 else 650+i*24))
        pg.display.flip()
        clock.tick(50)


if __name__ == '__main__':
    check() if '--check' in sys.argv else view()
