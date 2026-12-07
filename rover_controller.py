"""Portable control core. Pass elapsed seconds, 16 line booleans (right first)
and signed wheel counts relative to phase start. Outputs are mm/s.
"""
import math

TICK = math.pi * 30 / 391
DIRECTIONS = ((1, 0), (0, 1), (-1, 0), (0, -1))


class Controller:
    def __init__(self, route=None, predictive=False, policy="frontier"):
        self.route = route
        self.predictive = predictive
        self.policy = policy
        self.mode = "follow"
        self.heading = self.node = self.index = 0
        self.last = 0
        self.nodes = [[0, 0, {}, set()]]

    def register(self, distance, exits, finish=False):
        length = distance - self.last
        self.last = distance
        old = self.nodes[self.node]
        dx, dy = DIRECTIONS[self.heading]
        x, y = old[0] + length*dx, old[1] + length*dy
        dest = len(self.nodes)
        if not finish:
            for i, n in enumerate(self.nodes):
                if (x-n[0])**2 + (y-n[1])**2 < 85**2:
                    dest = i
                    break
        if dest == len(self.nodes):
            self.nodes.append([x, y, {}, set()])
        back = (self.heading+2) % 4
        old[2][self.heading] = (dest, length)
        self.nodes[dest][2][back] = (self.node, length)
        self.nodes[dest][3].update(exits)
        self.nodes[dest][3].add(back)
        self.node = dest

    def path(self, start, goal=None):
        queue = [(0, start)]
        costs = {start: 0}
        parents = {}
        while queue:
            queue.sort(reverse=True)
            dist, i = queue.pop()
            if dist != costs[i]:
                continue
            n = self.nodes[i]
            if i == goal or (goal is None and any(h not in n[2] for h in n[3])):
                result = []
                while i != start:
                    parent, h = parents[i]
                    result.append((parent, h, i))
                    i = parent
                result.reverse()
                return result
            for h, (j, length) in n[2].items():
                cost = dist + length
                if j not in costs or cost < costs[j]:
                    costs[j] = cost
                    parents[j] = (i, h)
                    queue.append((cost, j))
        return []

    def replay_plan(self):
        if self.mode != "finished":
            raise ValueError("Dry run incomplete")
        return [(h, self.nodes[i][2][h][1]) for i,h,j in self.path(0,self.node)]

    def choose(self, exits):
        if self.route is not None:
            self.index += 1
            return self.route[self.index][0] if self.index < len(self.route) else -1
        priority = (1,0,3,2) if self.policy == "left" else (3,0,1,2)
        options = [(self.heading+d)%4 for d in priority if (self.heading+d)%4 in exits]
        if self.policy == "frontier":
            for h in options:
                if h not in self.nodes[self.node][2]:
                    return h
            path = self.path(self.node)
            if path:
                return path[0][1]
        return options[0]

    def update(self, seconds, bits, counts):
        if self.mode in ("finished","timeout","mismatch"):
            return 0,0
        if seconds >= (180 if self.route is None else 150):
            self.mode = "timeout"
            return 0,0
        d = sum(counts)*TICK/2
        diff = (counts[1]-counts[0])*TICK
        if self.mode == "turn":
            error = self.target-diff
            if abs(error)<0.55:
                self.mode = "follow"
            v = max(-110,min(110,3*error))
            return -v,v
        if self.mode == "center":
            error = self.target-d
            if error>1:
                v = min(100,max(3,4*error))
                return v,v
            self.register(d,self.exits)
            h = self.choose(self.exits)
            if h not in self.exits:
                self.mode = "mismatch"
                return 0,0
            self.target = diff+146*(0,1,2,-1)[(h-self.heading)%4]*math.pi/2
            self.heading = h
            self.mode = "turn"
            return 0,0
        if self.mode == "follow":
            if any(bits) and not(bits[0] or bits[15]):
                correction = 1.8*sum(-51+i*102/15 for i in range(16) if bits[i])/sum(bits)
                v = 200 if self.route is None else 280
                if self.predictive and self.route:
                    remaining = self.route[self.index][1]-(d-self.last)
                    v = min(480, math.sqrt(110**2+1300*max(0,remaining-142)))
                return v-correction,v+correction
            self.origin = d
            self.mode = "scan"
            self.dark = not any(bits)
            self.right = self.left = False
            self.wide = None
        if all(bits):
            if self.wide is None:
                self.wide = d
            if d-self.wide>34:
                self.register(d,[],True)
                self.mode = "finished" if self.route is None or self.index==len(self.route)-1 else "mismatch"
                return 0,0
        else:
            self.wide = None
        self.right |= bool(bits[0])
        self.left |= bool(bits[15])
        if self.dark and d-self.origin<35 and any(bits[5:11]) and not(self.right or self.left):
            self.mode = "follow"
            return 65,65
        if d-self.origin>=58:
            self.exits = [(self.heading+2)%4]
            if self.right:
                self.exits.append((self.heading-1)%4)
            if self.left:
                self.exits.append((self.heading+1)%4)
            if any(bits[5:11]):
                self.exits.append(self.heading)
            self.target = self.origin+130-(0 if self.right or self.left else 12)
            self.mode = "center"
        return 90,90
