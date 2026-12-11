"""Five-robot mission, discrete Imperialist Competitive Algorithm and traffic interlock."""
from collections import Counter, deque
from dataclasses import dataclass
from functools import lru_cache
from itertools import combinations
from random import Random

WIDTH, HEIGHT, PITCH = 11, 7, 1.18
RACK_ORIGINS = {'S1': (2, 1), 'S2': (2, 4), 'S3': (7, 1), 'S4': (7, 4)}
RACKS = frozenset((a+dx,b+dy) for a,b in RACK_ORIGINS.values()
                  for dx in (0,1) for dy in (0,1))
BOXES = tuple('ABCDE')
SHELF_TOP = 0.89
FLOOR = frozenset((x, y) for x in range(WIDTH) for y in range(HEIGHT)) - RACKS
STARTS = ((0, 2), (0, 5), (3, 6), (4, 0), (1, 0))
BATTERIES = (40, 42, 44, 44, 3)
COLORS = ('#138ac6', '#d66932', '#21a47b', '#a160b5', '#d49e14')
RESERVE = 1
FULL = 48
PORT = (0, 3)
CHARGERS = ((0, 0), (0, 6), (10, 0), (10, 6))


@dataclass(frozen=True)
class ShelfSlot:
    rack: str
    bay: int

    @property
    def id(self):
        return f'{self.rack}-{self.bay}'

    @property
    def approach(self):
        a,b = RACK_ORIGINS[self.rack]
        return a + self.bay - 1, (0 if b == 1 else 6)

    @property
    def surface(self):
        x,y = xy(self.approach)
        inward = 1 if self.approach[1] == 0 else -1
        return (x, y + inward*(1.5*PITCH-0.72), SHELF_TOP)


SLOTS = {slot.id:slot for rack in RACK_ORIGINS for bay in (1,2)
         for slot in (ShelfSlot(rack,bay),)}


@dataclass(frozen=True)
class Job:
    name: str
    slot: ShelfSlot

    @property
    def drop(self):
        return self.slot.approach


def allocate_slots(boxes, grid, occupied=()):
    """Balance inventory across shelves, then minimize travel to the selected bays."""
    occupied = set(occupied)
    load = Counter(SLOTS[s].rack for s in occupied)
    costs = {}
    for slot in SLOTS.values():
        path = grid.path(PORT, slot.approach)
        if slot.id not in occupied and path:
            costs[slot] = len(path)-1
    if len(costs) < len(boxes):
        raise ValueError('Insufficient reachable, free shelf bays')

    def rank(batch):
        counts = load + Counter(slot.rack for slot in batch)
        return sum(n*n for n in counts.values()), sum(costs[s] for s in batch)

    best = min(combinations(costs,len(boxes)), key=rank)
    # Start long hauls earlier while the next FIFO carton is being picked.
    ordered = sorted(best, key=lambda s: (-costs[s],s.id))
    return tuple(Job(name,slot) for name,slot in zip(boxes,ordered))


def xy(cell):
    return ((cell[0] - 5) * PITCH, (cell[1] - 3) * PITCH)


def neighbors(cell):
    x, y = cell
    return ((x + 1, y), (x, y + 1), (x - 1, y), (x, y - 1))


class Grid:
    def __init__(self, obstacles=()):
        self.free = FLOOR.difference(obstacles)
        self.paths = {}
        # Unit-cost Dijkstra using a FIFO frontier and a fixed tie-breaking order.
        for start in sorted(self.free):
            paths = {start: (start,)}
            queue = deque([start])
            while queue:
                current = queue.popleft()
                for nxt in neighbors(current):
                    if nxt in self.free and nxt not in paths:
                        paths[nxt] = paths[current] + (nxt,)
                        queue.append(nxt)
            self.paths[start] = paths

    def path(self, a, b):
        return self.paths.get(a, {}).get(b)


def safe_step(current, following, free):
    """Disjoint closed unit grid segments, including the points of waiting robots."""
    if len(following) != len(current) or len(set(current)) != len(current) or len(set(following)) != len(current):
        return False
    occupied = set(current)
    return all(a in free and b in free and
               (b == a or (b in neighbors(a) and b not in occupied))
               for a, b in zip(current, following))


def schedule(routes, free):
    # A vacated cell is released in the next slot. Contending robots alternate priority.
    index = [0] * len(routes)
    current = tuple(route[0] for route in routes)
    result = [current]
    while any(k + 1 < len(route) for k, route in zip(index, routes)):
        reserved = set(current)
        following = list(current)
        for offset in range(len(routes)):
            i = (len(result) - 1 + offset) % len(routes)
            if index[i] + 1 < len(routes[i]):
                nxt = routes[i][index[i] + 1]
                if nxt not in reserved:
                    following[i] = nxt
                    index[i] += 1
                    reserved.add(nxt)
        following = tuple(following)
        if following == current:
            return None
        if not safe_step(current, following, free):
            raise RuntimeError('Invalid traffic reservation')
        result.append(following)
        current = following
    return result


def candidates(grid, start, goal, charge):
    if start == goal:
        return [(start,)]
    direct = grid.path(start, goal)
    if not direct:
        return []
    choices = set()
    for mid in sorted(grid.free):
        first, second = grid.path(start, mid), grid.path(mid, goal)
        if first and second:
            path = first + second[1:]
            if len(set(path)) == len(path) and len(path) - 1 <= charge:
                choices.add(path)
    return sorted(choices, key=lambda route: (len(route), route != direct, route))


def conflict_counts(routes):
    shared = sum(len(set(a) & set(b)) for a, b in combinations(routes, 2))
    concurrent = 0
    for t in range(1, max(map(len, routes))):
        starts = [p[min(t - 1, len(p) - 1)] for p in routes]
        ends = [p[min(t, len(p) - 1)] for p in routes]
        concurrent += sum(v - 1 for v in Counter(ends).values())
        concurrent += sum(a != b and b in starts for a, b in zip(starts, ends))
    return shared, concurrent


def plan(positions, goals, batteries, obstacles=(), seed=25):
    grid = Grid(obstacles)
    parked = {p for p, goal in zip(positions, goals) if p == goal}
    aisles = Grid(parked.union(obstacles))
    choices = [candidates(aisles, p, goal, charge)
               for p, goal, charge in zip(positions, goals, batteries)]
    if not all(choices):
        raise ValueError('Fleet stopped: no route within the available charge.')
    rng = Random(seed)

    @lru_cache(None)
    def evaluate(country):
        routes = [pool[g] for pool, g in zip(choices, country)]
        distance = sum(len(p) - 1 for p in routes)
        shared, concurrent = conflict_counts(routes)
        slots = schedule(routes, grid.free)
        score = distance + 1.5 * shared + 4 * concurrent
        score += (0.5 * (len(slots) - 1)) if slots is not None else 10000
        return score, distance, shared, concurrent

    def sample(i):
        # Direct/near-shortest alternatives are useful seeds for energy-limited missions.
        n = len(choices[i])
        return rng.randrange(min(n, 5) if rng.random() < 0.65 else n)

    baseline = (0,) * len(choices)
    population = [baseline] + [tuple(sample(i) for i in range(len(choices))) for _ in range(39)]
    population.sort(key=evaluate)
    empires = [[leader] for leader in population[:4]]
    for i, colony in enumerate(population[4:]):
        empires[i % 4].append(colony)
    for _ in range(18):
        for empire in empires:
            leader = empire[0]
            for j in range(1, len(empire)):
                child = [a if rng.random() < 0.55 else b for a, b in zip(leader, empire[j])]
                if rng.random() < 0.48:
                    i = rng.randrange(len(child))
                    child[i] = sample(i)
                empire[j] = tuple(child)
            empire.sort(key=evaluate)  # Colonies may displace their imperialist.
        def power(empire):
            return evaluate(empire[0])[0] + 0.15 * sum(evaluate(c)[0] for c in empire) / len(empire)
        empires.sort(key=power)
        if len(empires) > 1:
            empires[0].append(empires[-1].pop())
            if not empires[-1]:
                empires.pop()
    best = min((c for e in empires for c in e), key=evaluate)
    routes = [pool[g] for pool, g in zip(choices, best)]
    slots = schedule(routes, grid.free)
    if slots is None:
        raise ValueError('Fleet stopped: ICA found no conflict-free schedule.')
    def metrics(country):
        score, distance, shared, conflicts = evaluate(country)
        return dict(score=score, distance=distance, shared_cells=shared,
                    unreserved_conflicts=conflicts, schedulable=score < 10000)
    return slots, dict(baseline=metrics(baseline), selected=metrics(best),
                       slots=len(slots)-1, evaluations=evaluate.cache_info().currsize,
                       routes=routes)
