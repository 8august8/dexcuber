"""CFOP from 54 normalized URFDLB facelets. Use score, route = select(state)."""

from collections import defaultdict
from dataclasses import dataclass
from functools import lru_cache
from heapq import heappop, heappush, nsmallest
from itertools import permutations, product
from typing import NamedTuple
import numpy as np
from kociemba.pykociemba.cubiecube import CubieCube, moveCube
from kociemba.pykociemba.facecube import FaceCube
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial.transform import Rotation as Rot


# cfop_hand/scene.py

X, Y, Z = np.eye(3)

# cfop_hand/motion.py

AXES = dict(zip("RLBFUD", [X, -X, Y, -Y, Z, -Z]))

# cfop_hand/observe.py

ORDER = "URFDLB"

SOLVED = "".join((letter * 9 for letter in ORDER))

NORMAL = np.array([AXES[f] for f in ORDER])

RIGHT = np.array([X, Y, X, X, -Y, -X])

UP = np.array([Y, Z, Z, -Y, Z, Z])


def check_stage(state, base, stage):
    if stage == "PLL":
        return state == SOLVED
    bottom = ORDER.index(base)
    top = (bottom + 3) % 6
    pos = (
        NORMAL[:, None, :]
        + np.tile([-1, 0, 1], 3)[None, :, None] * RIGHT[:, None, :]
        + np.repeat([1, 0, -1], 3)[None, :, None] * UP[:, None, :]
    )
    depth = pos.reshape(54, 3) @ NORMAL[bottom]
    if stage == "Cross":
        mask = (depth == 1) & (np.abs(pos.reshape(-1, 3)).sum(1) == 2)
    elif stage == "F2L":
        mask = depth >= 0
    elif stage == "OLL":
        mask = (depth >= 0) | (np.arange(54) // 9 == top)
    else:
        raise ValueError(stage)
    return all((state[j] == SOLVED[j] for j in np.flatnonzero(mask)))


# handskills/whole.py

SLOTS = ("FR", "FL", "BL", "BR")


def from_stickers(state):
    if len(state) != 54 or sorted(state) != sorted(SOLVED):
        raise ValueError("Expected 54 facelets")
    q = FaceCube(state).toCubieCube()
    if q.verify() != 0 or q.toFaceCube().to_String() != state:
        raise ValueError("Invalid facelets or impossible cube")
    return q


def solved_slots(q):
    return {
        name
        for i, name in enumerate(SLOTS)
        if q.cp[i + 4] == i + 4 and q.co[i + 4] == 0 and (q.ep[i + 8] == i + 8) and (q.eo[i + 8] == 0)
    }


# handskills/f2l.py


def shift(key, effect):
    c, o, e, p = key
    j = effect.cp.index(c)
    k = effect.ep.index(e)
    return (j, (o + effect.co[j]) % 3, k, (p + effect.eo[k]) % 2)


# handskills/oll.py

ANTI = "R U' U' R' U' R U' R'"

SUNE = "R U R' U R U' U' R'"

# handskills/orient.py

MASKS = {"1212": "21", "1122": "22", "0021": "23", "0012": "24", "0102": "25", "0111": "26", "0222": "27"}

OLL = {
    "21": "R U' U' R' U' R U R' U' R U' R'",
    "22": f"{ANTI} U' {ANTI}",
    "23": f"{SUNE} U {ANTI}",
    "24": f"{SUNE} U' {ANTI}",
    "25": "R U' U' R' U' R U R' U' R U R' U' R U' R'",
    "26": ANTI,
    "27": SUNE,
}

# handskills/orient_masks.py


def canonical(corners, edges):
    c = "".join(map(str, corners))
    e = "".join(map(str, edges))
    return min((c[i:] + c[:i] + e[i:] + e[:i] for i in range(4)))


# handskills/universal.py


def opposite(token):
    return token[0] if token.endswith("'") else token + "'"


def invert(alg):
    return " ".join((opposite(t) for t in reversed(alg.split())))


def alphabet(faces):
    return tuple((t for f in faces for t in (f, f + "'")))


@lru_cache(4096)
def effect(text):
    q = CubieCube()
    for t in text.split():
        assert len(t) == 1 or t[1:] in ("'", "2")
        turn = moveCube[ORDER.index(t[0])]
        for _ in range(3 if t.endswith("'") else 2 if t.endswith("2") else 1):
            q.multiply(turn)
    return q


def advance(q, text):
    a = CubieCube(q.cp, q.co, q.ep, q.eo)
    if text:
        a.multiply(effect(text))
    return a


def stickers(q):
    return q.toFaceCube().to_String()


class View(NamedTuple):
    centres: str
    slots: tuple
    table: dict

    def observe(self, state):
        return "".join((state[i] for i in self.slots)).translate(self.table)

    def original(self, text):
        return text.translate(str.maketrans(ORDER, self.centres))

    def relative(self, text):
        return text.translate(self.table)


@lru_cache(1)
def views():
    normals = NORMAL.astype(int)
    pos = (
        normals[:, None, :]
        + np.tile([-1, 0, 1], 3)[None, :, None] * RIGHT[:, None, :]
        + np.repeat([1, 0, -1], 3)[None, :, None] * UP[:, None, :]
    ).reshape(54, 3)
    faces = np.repeat(normals, 9, axis=0)
    result = {}
    for up in normals:
        for right in normals:
            if up @ right:
                continue
            basis = np.array([right, np.cross(up, right), up])
            idx = (faces @ basis @ normals.T).argmax(axis=1)
            p = pos @ basis
            row = 1 - (p * UP[idx]).sum(axis=1)
            col = 1 + (p * RIGHT[idx]).sum(axis=1)
            slots = tuple(map(int, 9 * idx + 3 * row + col))
            code = "".join((ORDER[i] for i in idx[::9]))
            assert len(set(slots)) == 54
            result[code] = View(code, slots, str.maketrans(code, ORDER))
    assert len(result) == 24 and result[ORDER].slots == tuple(range(54))
    return result


def reverse_search(goal, arcs, previous):
    queue = [(0, "", goal)]
    best = {}
    while queue:
        price, seq, here = heappop(queue)
        if here in best:
            continue
        best[here] = (price, seq)
        for arc, weight in arcs.items():
            prev = previous(here, arc)
            if prev not in best:
                heappush(queue, (price + weight, (arc + " " + seq).rstrip(), prev))
    return best


PRICE = {"U": 435, "U'": 492, "R": 370, "R'": 360, "L": 370, "L'": 360, "F": 465, "F'": 700}

PRE_TO_HAND = str.maketrans("RFLD", "RULF")


def opening_hand(text):
    return text.translate(PRE_TO_HAND)


@lru_cache(None)
def sides():

    def prev(key, t):
        a = effect(t)
        return (a.ep[key[0]], a.ep[key[1]])

    return reverse_search((4, 6), {t: PRICE[t] for t in alphabet("RLU")}, prev)


class Bottom(NamedTuple):
    centres: str
    before_x: str
    orient_edges: str
    sides: str

    def sequence(self):
        return " ".join((t for t in self[1:] if t))

    def hand(self):
        return " ".join(
            (
                t
                for t in (
                    opening_hand(self.before_x),
                    "x+" if self.before_x else "",
                    self.orient_edges,
                    self.sides,
                )
                if t
            )
        )

    def fallback(self):
        return "L" in self.before_x or "L" in self.orient_edges


def pair_arcs(held):
    arcs = {t: PRICE[t] for t in alphabet("U")}
    for f, start in zip(SLOTS, ["R", "L'", "L", "R'"]):
        if f in held:
            continue
        for middle in ("U", "U'", "U U", "U' U'"):
            alg = f"{start} {middle} {opposite(start)}"
            arcs[alg] = sum((PRICE[t] for t in alg.split())) - 85
    return arcs


@lru_cache(None)
def insert_table(slot, locked):
    i = SLOTS.index(slot)
    arcs = pair_arcs(locked)
    rev = {arc: effect(invert(arc)) for arc in arcs}
    return reverse_search((4 + i, 0, 8 + i, 0), arcs, lambda k, t: shift(k, rev[t]))


def corner_mask(q):
    w = "".join(map(str, q.co[:4]))
    return min((w[k:] + w[:k] for k in range(4)))


ALIGN = ("", "U", "U'", "U U")


def orient_options(q):
    assert not any(q.eo) and len(solved_slots(q)) == 4
    if not any(q.co):
        yield ("", q)
        return
    alg = OLL[MASKS[corner_mask(q)]]
    for before in ALIGN:
        word = (before + " " + alg).strip()
        post = advance(q, word)
        if not any(post.co):
            yield (word, post)


class Solution(NamedTuple):
    opening: Bottom
    slots: tuple
    oll: str
    pll: str
    pll_case: str

    def segments(self):
        return {
            "Cross": self.opening.sequence(),
            "F2L": " ".join((a for _, a in self.slots)),
            "OLL": self.oll,
            "PLL": self.pll,
        }

    def sequence(self):
        return " ".join((v for v in self.segments().values() if v))

    def tokens(self):
        return self.sequence().split()

    def original(self):
        return views()[self.opening.centres].original(self.sequence())

    def hand(self):
        return " ".join((v for v in (self.opening.hand(), *list(self.segments().values())[1:]) if v))


# handskills/reorient.py

QX = Rot.from_rotvec(X * np.pi / 2).as_matrix().round()

QY = Rot.from_rotvec(-Z * np.pi / 2).as_matrix().round()

# handskills/reorient_cases.py

TURN = {"x": QX, "x'": QX.T, "y": QY, "y'": QY.T}

# handskills/reorient_views.py


def name(frame):
    return "".join(
        (next((k for k in "URFDLB" if np.array_equal(frame @ AXES[k], AXES[side]))) for side in "UF")
    )


def frames():
    options = {}
    for order in permutations(range(3)):
        for signs in product((-1, 1), repeat=3):
            frame = np.eye(3)[list(order)] * signs
            if np.linalg.det(frame) > 0:
                options[name(frame)] = frame
    assert len(options) == 24
    return options


@lru_cache(maxsize=1)
def routes():
    all_frames = frames()
    best = {}
    todo = [(0, (), "UF")]
    while todo:
        cost, path, key = heappop(todo)
        if key in best:
            continue
        best[key] = path
        for axis, rotation in TURN.items():
            entry = name(rotation.T @ all_frames[key])
            step_ms = 900 if axis.startswith("x") else 944
            heappush(todo, (cost + step_ms, (axis, *path), entry))
    assert len(best) == 24
    return best


# handskills/pickup.py


def _frame(centres):
    if centres not in views():
        raise ValueError("Expected the six final centre colours in URFDLB order")
    up, right = (AXES[centres[0]], AXES[centres[1]])
    return np.column_stack((right, np.cross(up, right), up))


def path(centres, pre_x=False):
    goal = QX.T if pre_x else np.eye(3)
    return routes()[name(_frame(centres) @ goal.T)]


# handskills/ruf_pll.py

WORDS = {
    "Aa": "U R U' R F F R' U R' U' R' R' F F R R",
    "Ab": "R' R' F R U R' U' R' F F R U R U' R' F R R",
    "E": "U R' U R' F' U' F U R R U' R' U U F' U' F U U R",
    "F": "F' U' F U F R U R' R' F' R F R U' R' R' F' R",
    "Ga": "U R R F' U' R' U' R U F F R U R U' R' F' R R U",
    "Gb": "R' R' F R U R' U' R' F F U' R' U R U F R R U U",
    "Gc": "U R' R' F F R U U R U U R' F R U R' U' R' F R R U",
    "Gd": "R F' U R' U' R F R U' R U' R' U R' U R' R' U'",
    "H": "R R U U R' U U R' R' U U R' R' U U R' U U R' R'",
    "Ja": "R' F R' U' R' R' U' R' R' U R' F' R U R R",
    "Jb": "U' R U U F U' R' U R U F' U R' U'",
    "Na": "R F U' R' U R U F F R' F U F' R F U' R' U",
    "Nb": "R U' R' R' F F U' R F F R' U F F R R U R'",
    "Ra": "R U' R F F U R U R U' R' U' F F R R",
    "Rb": "U' R' U U R U U R' F R U R' U' R' F' R R U'",
    "T": "R U R' U' R' F R R U' R' U' R U R' F' U U",
    "V": "U R' F R' U R' U' R' R' F F R' F U R' F' R R F U U",
    "Y": "F U R U' R' F R U' R' U R U R' R' F' R F' U",
    "Z": "R U R' U R' U' R' U R U' R' U' R' R' U R U U",
    "Ua": "R U' R U R U R U' R' U' R' R'",
    "Ub": "R R U R U R' U' R' U' R' U R'",
    "AUF": "",
}


def clean_alignments(seq):
    out = []
    pending = 0
    for t in seq.split() + [None]:
        if t in ("U", "U'"):
            pending += 1 if t == "U" else -1
        else:
            out.extend(ALIGN[(0, 1, 3, 2)[pending % 4]].split())
            pending = 0
            if t:
                out.append(t)
    return " ".join(out)


@lru_cache(1)
def table():
    lut = {}
    for name, base in WORDS.items():
        for head, tail in product(ALIGN, repeat=2):
            seq = clean_alignments(" ".join([head, base, tail]))
            key = stickers(effect(invert(seq)))
            item = (bool(head or tail), len(seq.split()), name, seq)
            if key in lut:
                assert lut[key][2] == name
            lut[key] = min(item, lut.get(key, item))
    assert len(lut) == 288
    return {k: v[2:] for k, v in lut.items()}


def choose(state):
    return table().get(state)


# handskills/cross_hl.py

N = 12 * 12 * 2048

GOAL = 2 * N

COSTS = {
    "direct": {"R": 334, "R'": 330, "U": 452, "U'": 560, "F": 630, "F'": 934, "L": 5500, "L'": 5500},
    "safe": {"R": 334, "R'": 330, "U": 463, "F": 794, "L": 7500, "L'": 7500},
    "thumb": {"R": 334, "R'": 330, "U": 463, "F": 822, "F'": 1235, "L": 7500, "L'": 7500},
}

COSTS["lead"] = COSTS["safe"] | {"U'": 565}

COSTS["both"] = {"R": 302, "R'": 302, "L": 478, "L'": 478, "U": 365, "U'": 425, "F": 554}


def index(q):
    return 2048 * (12 * q.ep.index(7) + q.ep.index(5)) + sum((e << i for i, e in enumerate(q.eo[:11])))


def all_nodes():
    a, b, z = np.indices((12, 12, 2048), dtype=np.int32).reshape(3, -1)
    m = a != b
    return (a[m], b[m], z[m])


@lru_cache(1)
def edges():
    a, b, z = all_nodes()
    ids = 2048 * (12 * a + b) + z
    masks = np.arange(2048)[:, None] >> np.arange(11) & 1
    bits = np.c_[masks, masks.sum(1) % 2]
    ok = (a == 7) & (bits[z, 7] == 0)
    transit = {}
    for face in "RUFLD":
        for token in (face, face + "'"):
            q = effect(token)
            dest = np.argsort(q.ep).astype(np.int32)
            flips = (bits[:, q.ep] ^ q.eo)[:, :11] @ (1 << np.arange(11))
            transit[token] = 2048 * (12 * dest[a] + dest[b]) + flips[z].astype(np.int32)
    assert len(ids) == 270336 and ok.sum() == 11264
    return (ids, ok, transit)


@dataclass
class Graph:
    distance: np.ndarray
    previous: np.ndarray
    token: np.ndarray
    codes: list

    def route(self, q):
        start = i = index(q)
        if self.previous[i] < 0:
            return None
        first = []
        last = []
        while i != GOAL:
            tok = self.codes[self.token[i]]
            if tok:
                (first if i < N else last).append(tok)
            i = self.previous[i]
        cost = int(self.distance[start]) - (0 if first else 920)
        return (cost, " ".join(first), " ".join(last))


@lru_cache(4)
def graph(name="direct"):
    ids, ok, transit = edges()
    price = COSTS[name]
    sources = []
    targets = []
    costs = []
    codes = [""]

    def add(src, dst, cost):
        sources.append(np.asarray(src, dtype=np.int32))
        targets.append(np.asarray(dst, dtype=np.int32))
        costs.append(np.full(len(src), cost, dtype=np.float64))

    operations = []
    for t, after in transit.items():
        if t[0] in "RFD" and opening_hand(t) in price:
            add(ids, after, price[opening_hand(t)])
            operations.append(t)
        if t in price:
            add(ids[ok] + N, after[ok] + N, price[t])
            operations.append(t)
    add(ids[ok], ids[ok] + N, 920)
    add([N + 2048 * (7 * 12 + 5)], [GOAL], 1)
    target = np.concatenate(targets)
    source = np.concatenate(sources)
    matrix = csr_matrix((np.concatenate(costs), (target, source)), shape=(GOAL + 1, GOAL + 1))
    distance, previous = dijkstra(matrix, indices=GOAL, return_predecessors=True)
    token = np.zeros(GOAL + 1, dtype=np.int8)
    for j, (src, dst, op) in enumerate(zip(sources, targets, operations), 1):
        codes.append(op)
        token[src[previous[src] == dst]] = j
    assert (previous[:N] >= 0).sum() == 9 * 11 * 2048
    assert (previous[N:GOAL] >= 0).sum() == 11264
    return Graph(distance - 1, previous, token, codes)


# handskills/slot_search.py

SLOT_WIDTH = 410

ALTERNATIVES = 16


def transition(q):
    assert not any(q.eo)
    out = bytearray(range(256))
    for k, c in enumerate(q.cp):
        for r in range(3):
            out[c + 8 * r] = k + 8 * ((r + q.co[k]) % 3)
    for k, e in enumerate(q.ep):
        out[24 + e] = 24 + k
    return bytes(out)


def encode(q):
    perm = transition(q)
    return perm[:8] + perm[24:36]


def decode(z):
    q = CubieCube()
    for c, p in enumerate(z[:8]):
        q.cp[p % 8] = c
        q.co[p % 8] = p // 8
    for e, p in enumerate(z[8:]):
        q.ep[p - 24] = e
    return q


def slots(z):
    return (
        (z[4] == 4 and z[16] == 32)
        + 2 * (z[5] == 5 and z[17] == 33)
        + 4 * (z[6] == 6 and z[18] == 34)
        + 8 * (z[7] == 7 and z[19] == 35)
    )


@lru_cache(None)
def tf(alg):
    return transition(effect(alg))


@lru_cache(None)
def price(text, side, low=True):
    t = text.split()
    c = 0
    for j, m in enumerate(t):
        if m[0] in "RL":
            h = m[0]
            c += 313 + (526 if h != side else 0)
            side = h
        else:
            cross = (m == "U") != (side == "R")
            c += 215 + 44 * cross
            if j + 1 == len(t) or t[j + 1][0] != side:
                c += 207
            elif t[j + 1] in ("L", "R'"):
                c += 35
    if low:
        c -= 213 * sum(
            ((a, b, d) in (("R'", "U'", "R"), ("L", "U", "L'")) for a, b, d in zip(t, t[1:], t[2:]))
        )
    return (c, side)


@lru_cache(2)
def dictionary(depth=10):
    steps = defaultdict(list)
    arcs = [
        (face + suffix, tf(face + suffix), face, 2 if suffix == "2" else 1)
        for face in "RLU"
        for suffix in ("", "'", "2")
    ]

    def visit(tr, word, last, d):
        if last in ("R", "L") and tr[28] == 28 and (tr[30] == 30):
            solved = slots(tr[:8] + tr[24:36])
            if solved != 15:
                alg = " ".join((m if not m.endswith("2") else m[0] + " " + m[0] for m in word))
                for i in range(4):
                    if solved >> i & 1:
                        continue
                    c = tr.index(i + 4)
                    e = tr.index(i + 32)
                    steps[i, c, e].append((solved, alg, tr))
        if d >= depth:
            return
        for m, a, f, cost in arcs:
            if f == last or (last == "L" and f == "R") or d + cost > depth:
                continue
            visit(tr.translate(a), word + (m,), f, d + cost)

    visit(bytes(range(256)), (), "", 0)
    return dict(steps)


@lru_cache(None)
def options(h, i, c, e, side, k, low):
    best = []
    for solved, alg, tr in dictionary().get((i, c, e), ()):
        if solved & h != h:
            continue
        fee, after = price(alg, side, low)
        best.append((fee, alg, after, tr))
    if not best:
        held = frozenset((s for j, s in enumerate(SLOTS) if h >> j & 1))
        _, alg = insert_table(SLOTS[i], held)[c % 8, c // 8, e - 24, 0]
        fee, after = price(alg, side, low)
        best.append((fee, alg, after, tf(alg)))
    return nsmallest(k, best)


@lru_cache(None)
def top(z):
    q = decode(z)
    choices = []
    for word, post in orient_options(q):
        name, alg = choose(stickers(post))
        choices.append((word, name, alg))
    return choices


@lru_cache(None)
def finish(z, side, low):
    best = None
    for oll, name, pll in top(z):
        total, _ = price((oll + " " + pll).strip(), side, low)
        total += 18000 * ("F" in pll)
        row = (total, oll, name, pll)
        if best is None or row < best:
            best = row
    return best


def guide(z, h):
    buried = (
        (z[4] & 4 > 0)
        + (z[5] & 4 > 0)
        + (z[6] & 4 > 0)
        + (z[7] & 4 > 0)
        + (z[16] > 31)
        + (z[17] > 31)
        + (z[18] > 31)
        + (z[19] > 31)
    )
    solved = h.bit_count()
    return 2580 * (4 - solved) + 350 * (buried - 2 * solved)


def expand(paths, n, k, low):
    done = {}
    for _ in range(4):
        nxt = {}
        for _, cost, q, side, chain, bottom in paths:
            h = slots(q)
            if h == 15:
                done[q, side] = (cost, chain, bottom)
                continue
            for i, tag in enumerate(SLOTS):
                if h >> i & 1:
                    continue
                for fee, alg, hand, tr in options(h, i, q[i + 4], q[i + 16], side, k, low):
                    a = q.translate(tr)
                    here = cost + fee
                    if (a, hand) in nxt and nxt[a, hand][1] <= here:
                        continue
                    b = slots(a)
                    assert (h | 1 << i) & b == h | 1 << i
                    if b == 15:
                        if (a, hand) not in done or done[a, hand][0] > here:
                            done[a, hand] = (here, chain + ((tag, alg),), bottom)
                    else:
                        nxt[a, hand] = (here + guide(a, b), here, a, hand, chain + ((tag, alg),), bottom)
        paths = nsmallest(n, nxt.values())
        if not paths:
            break
    return done


@lru_cache(None)
def endings():
    queue = [(0, "", (4, 6))]
    ways = defaultdict(list)
    while queue:
        _, alg, loc = heappop(queue)
        if len(ways[loc]) >= 12:
            continue
        ways[loc].append(alg)
        for f in "RLU":
            if alg.startswith(f) or (not alg and f == "U"):
                continue
            for end in ("", "'", "2"):
                t = f + end
                e = effect(t)
                word = ((f + " " + f if end == "2" else t) + " " + alg).strip()
                dest = (e.ep[loc[0]], e.ep[loc[1]])
                if len(ways[dest]) < 12:
                    heappush(queue, (price(word, "R")[0], word, dest))
    assert len(ways) == 90
    return ways


@lru_cache(None)
def front_cost(text, rot):
    low = False
    cost = 0
    for x in text.split():
        if x in ("R", "F"):
            if not low:
                cost += 212
            low = True
        elif low:
            cost += 212
            low = False
        if x == "U":
            cost += 414 if rot else 365
        elif x[0] == "R":
            cost += 174
            low = x == "R'"
        elif x == "F":
            cost += 426
        else:
            cost += 6000
    return cost + 212 * low


@lru_cache(None)
def deviations(depth):
    return [
        " ".join(u)
        for m in range(depth + 1)
        for u in product(("R", "R'", "F", "D"), repeat=m)
        if not any((a == opposite(b) for a, b in zip(u, u[1:])))
    ]


def first(q, pref, low, depth):
    tree = graph("safe")
    starts = {}
    for p in deviations(depth):
        a = advance(q, p)
        route = tree.route(a)
        if not route:
            continue
        _, rest, b = route
        u = (p + " " + rest).strip()
        if p and rest and (p.split()[-1] == opposite(rest.split()[0])):
            continue
        s = advance(a, rest + " " + b)
        if "L" in b and p:
            continue
        before = opening_hand(u)
        cost = 900 * bool(before) + 260 * bool(u or b) + front_cost(before, True) + front_cost(b, False)
        cost += 45 * before.count("F") + 65 * b.count("F")
        loc = (s.ep.index(4), s.ep.index(6))
        z = encode(s)
        for lr in [sides()[loc][1], *endings()[loc][:4]]:
            state = z.translate(tf(lr))
            c, side = price(lr, "R", low)
            base = cost + c
            if (state, side) in starts and starts[state, side][1] <= base:
                continue
            rank = base + guide(state, slots(state))
            if b and lr and (b.split()[-1] == opposite(lr.split()[0])):
                rank += 800
            starts[state, side] = (rank, base, state, side, (), Bottom(pref, u, b, lr))
    return nsmallest(24, starts.values())


@lru_cache(64)
def slot_select(s, fixed=None, n=SLOT_WIDTH, k=ALTERNATIVES, low=True, depth=2):
    from_stickers(s)
    best = None
    for pref, v in views().items():
        if fixed and pref != fixed:
            continue
        q = from_stickers(v.observe(s))
        if q.ep.index(7) in (2, 3, 10):
            continue
        starts = first(q, pref, low, depth)
        done = expand(starts, n, k, low)
        for (post, hand), (cost, chain, bottom) in done.items():
            if best and cost > best[0]:
                continue
            extra, oll, name, pll = finish(post, hand, low)
            total = cost + extra + 200
            if best is None or total <= best[0]:
                proposal = (total, Solution(bottom, chain, oll, pll, name))
                if best is None or proposal < best:
                    best = proposal
    if best is None:
        raise ValueError("This fixed orientation cannot reach the back bottom edge")
    return best


# handskills/cross_paths.py

CROSS_WIDTH = 4900

OPENINGS = 112

STARTS = 256

CROSS_ENDINGS = 8

MAX_VISITS = 3000

MAX_COST = 9100

LINE = (7 * 12 + 5) * 2048


@lru_cache(4)
def actions(inverse, mixed=False):
    name = "both" if mixed else "lead" if inverse else "safe"
    post_faces = "RULF" if mixed else "RUF"
    costs = COSTS[name]
    ids, _, transitions = edges()
    moves = [[], []]
    for token, after in transitions.items():
        for post in (False, True):
            if token[0] not in (post_faces if post else "RFD"):
                continue
            physical = token if post else opening_hand(token)
            if physical not in costs or (physical == "U'" and (not inverse or (post and (not mixed)))):
                continue
            transit = np.zeros(N, dtype=np.int32)
            transit[ids] = after
            moves[post].append((token, costs[physical], transit))
    return (graph(name).distance, moves)


def redundant(word, turn, reverse_available):
    if not word or word[-1][0] != turn[0]:
        return False
    if word[-1] != turn:
        return True
    n = 2 if reverse_available else 3
    return len(word) >= n and all((m == turn for m in word[-n:]))


def lines(q, inverse, limit=OPENINGS, mixed=False):
    distance, moves = actions(inverse, mixed)
    visits, cap = (16000, 15000) if mixed else (MAX_VISITS, MAX_COST)
    start = index(q)
    if not np.isfinite(distance[start]):
        return
    queue = [(int(distance[start]), 0, False, start, (), ())]
    for _ in range(visits):
        if not queue:
            break
        estimate, cost, post, i, before, after = heappop(queue)
        if estimate > cap:
            break
        if post and i == LINE:
            yield (" ".join(before), " ".join(after))
            limit -= 1
            if limit == 0:
                break
            continue
        if not post and i // (12 * 2048) == 7 and (not i >> 7 & 1):
            price = cost + (920 if before else 0)
            heappush(queue, (int(distance[i + N]) + price, price, True, i, before, after))
        word = after if post else before
        for turn, fee, transition in moves[post]:
            left_ready = (
                post
                and mixed
                and inverse
                and (next((m[0] for m in reversed(word) if m[0] in "LF"), "F") == "L")
            )
            if post and turn == "U'" and (not left_ready):
                continue
            reverse_available = (
                turn[0] in "RL"
                or (not post and inverse and (turn[0] == "F"))
                or (left_ready and turn == "U")
            )
            if redundant(word, turn, reverse_available):
                continue
            if post and (not after) and before and (before[-1] == opposite(turn)):
                continue
            j = int(transition[i])
            price = cost + fee
            rank = int(distance[j + post * N]) + price
            heappush(
                queue,
                (
                    rank,
                    price,
                    post,
                    j,
                    before if post else word + (turn,),
                    word + (turn,) if post else after,
                ),
            )


def grip_groups(word):
    grip, group = ("mid", [])
    for move in word.split():
        new = {"L": "inset", "F": "mid"}.get(move[0], grip)
        if new != grip:
            if group:
                yield (grip, " ".join(group))
            grip, group = (new, [])
        group.append(move)
    if group:
        yield (grip, " ".join(group))


def side_cost(after):
    if "L" not in after:
        return front_cost(after, False)
    fee = 0
    for grip, word in grip_groups(after):
        if grip == "inset":
            fee += 65 + price(word, "R")[0]
        else:
            fee += (490 if fee else 0) + front_cost(word, False)
    return fee


def cost(before, after):
    hand = opening_hand(before)
    return (
        900 * bool(hand)
        + 260 * bool(hand or after)
        + front_cost(hand.replace("U'", "U"), True)
        + 85 * hand.count("U'")
        + side_cost(after)
        + 45 * hand.count("F")
        + 65 * after.count("F")
    )


def candidates(q, pref, inverse, limit, take, mixed=False):
    starts = {}
    for before, after in lines(q, inverse, limit, mixed):
        stage = advance(q, (before + " " + after).strip())
        assert not any(stage.eo) and stage.ep[5] == 5 and (stage.ep[7] == 7)
        base = cost(before, after)
        loc = (stage.ep.index(4), stage.ep.index(6))
        z = encode(stage)
        alternatives = [sides()[loc][1], *endings()[loc][:CROSS_ENDINGS]]
        for lr in dict.fromkeys(alternatives):
            state = z.translate(tf(lr))
            fee, side = price(lr, "R")
            total = base + fee
            if (state, side) in starts and starts[state, side][1] <= total:
                continue
            rank = total + guide(state, slots(state))
            if after and lr and (after.split()[-1] == opposite(lr.split()[0])):
                rank += 800
            starts[state, side] = (rank, total, state, side, (), Bottom(pref, before, after, lr))
    return nsmallest(take, starts.values())


def openings(q, pref, limit=OPENINGS, take=STARTS, mixed=False):
    if q.ep.index(7) in (2, 3, 10) or (not mixed and (q.eo[10] or q.ep[10] == 5)):
        return []
    pool = {}
    for inverse in (False, True):
        for row in candidates(q, pref, inverse, limit, take, mixed):
            key = (row[2], row[3])
            if key not in pool or row < pool[key]:
                pool[key] = row
    return nsmallest(take, pool.values())


def evaluate(frames, n, k, limit, take, mixed):
    best = None
    for pref, q in frames:
        start = openings(q, pref, limit, take, mixed)
        if not start:
            continue
        done = expand(start, n, k, True)
        for (post, hand), (prefix, chain, bottom) in done.items():
            if best and prefix > best[0]:
                continue
            extra, oll, name, pll = finish(post, hand, True)
            score = prefix + extra + 200
            if best is None or score <= best[0]:
                proposal = (score, Solution(bottom, chain, oll, pll, name))
                if best is None or proposal < best:
                    best = proposal
    return best


@lru_cache(64)
def cross_select(s, fixed=None, n=CROSS_WIDTH, k=16, limit=OPENINGS, take=STARTS, allow_left=False):
    from_stickers(s)
    frames = []
    seen = set()
    for pref, view in sorted(views().items()):
        if fixed and pref != fixed:
            continue
        image = view.observe(s)
        if image not in seen:
            frames.append((pref, from_stickers(image)))
            seen.add(image)
    for mixed in (False, True) if allow_left else (False,):
        best = evaluate(frames, n, k, limit, take, mixed)
        if best is not None:
            return best
    return slot_select(s, fixed=fixed)


# handskills/human.py

LAST_LAYER = {
    "11220000": [22, "R U' U' R' U' R U' R' U' R U' U' R' U' R U' R'"],
    "11220011": [48, "U U F R U R' U' F' U R' F' U' F U R"],
    "11220101": [51, "R' F' U' F R U U F U R' U' R F' U U R' U R U"],
    "11220110": [47, "F F U U F' R U R' F U' F F R U' R' F R U R' U"],
    "11221001": [49, "U' R' U' R F U' R U R R U R R U' R' U F'"],
    "11221010": [52, "U' F U U F F U' R' F F R U F U' R' F R U' F'"],
    "11221100": [50, "F R U R' U' F' U U R' U' R' F R F' U R"],
    "11221111": [2, "U F U U R' U' R' R' F R R F' R R U R U U F' U"],
    "12120000": [21, "R U' U' R' U' R U R' U' R U' R'"],
    "12120011": [53, "R' F R R F' U R R U' F R F' R U' F' U U F R"],
    "12120101": [56, "U F R' F' R R U U F R R U R U' R' R' F' U R' U"],
    "12120110": [54, "U U R' R' F R F' U U R' F' U' R' U' R U F R U R R U"],
    "12121010": [55, "U F R U' R' F U R U' R' F' U U R U U R' U' F'"],
    "12121111": [1, "U U F R R F' U R' U' F R F R U' F' U R' F F R U'"],
    "02221111": [3, "R' U' F' U F R F R U R' U' F'"],
    "01111111": [4, "U' R' F R' F' R U R U' R' R' F R F F U' F U R"],
    "02220011": [5, "U' F' U' F F R' F' R R U' R' U'"],
    "01110011": [6, "U' F U R U' R' U R' F R F' U' F' U'"],
    "02221001": [7, "U F U R U' R' F' U' F U R U' R' F' U U"],
    "01110110": [8, "U U F R U R' F R' F' R U' F' U"],
    "01111100": [9, "U R' U' R' F R F' U F' U' F U R U"],
    "02221100": [10, "U F U F R' F' R U' R U R' U' F' U U"],
    "02220110": [11, "R' F' U' F U R U' R' F' U' F U R"],
    "01111001": [12, "U R' U U R R U U R R U' R R U' R F R F F U F R U"],
    "02221010": [13, "U U R U R' U U F' U' F F R' F' R R U U R'"],
    "01110101": [14, "R U' R' U U F R' F' R F' U F U R U R'"],
    "02220101": [15, "R U' R' U' F' U' F R' F R F' U U R U R'"],
    "01111010": [16, "U' R' F R U U F U' R U' R' U F' U' R' F' R"],
    "01021111": [17, "R R U' R F R' U R R U' R' F F U' F U R"],
    "00211111": [18, "R' F R R U R' R' F' R F R U' R' R' F F U' F U R U"],
    "00121111": [19, "U' R' U' F' U F F R R U R' F' R' F R R U' R' R' F' R"],
    "00001111": [20, "U R' U' F' U F R U R' U' R' F R F' U R"],
    "00210000": [23, "R U R' U R U' U' R' U R U' U' R' U' R U' R'"],
    "00120000": [24, "R U R' U R U' U' R' U' R U' U' R' U' R U' R'"],
    "01020000": [25, "R U' U' R' U' R U R' U' R U R' U' R U' R'"],
    "01110000": [26, "R U' U' R' U' R U' R'"],
    "02220000": [27, "R U R' U R U' U' R'"],
    "00000011": [28, "U U R U' R' F' R' U' R U R U R' U' R' F U R U'"],
    "00120110": [29, "U R U' R' U U R U R' U F R U R R U' F' U R U"],
    "00121100": [30, "U' R F' U R' R' F' R U' R U R' F R U' F R'"],
    "00120011": [31, "U' R' U' R U F R R F' U' F R R U R U' R F' U'"],
    "00121001": [32, "R' F' R U U F U' R U R' U F' U R' F R U'"],
    "00121010": [33, "U U R' R' F R R F' R R U R' U R R U U R U R F' U' F U"],
    "00120101": [34, "U' F R U R' U' R F' U R' U R U U F R' F'"],
    "01020011": [35, "U R' U U R' F R' U R' U' R' R' F' R U U F R F' U"],
    "01021001": [36, "U R' U' R U' R U R R U R R U' R' R' F R F F U F"],
    "01021100": [37, "U F R' F' U U R' F R R U R U' R F' R U U R U"],
    "01020110": [38, "F R R U' R R U' R R U R' F' U F U R U' R' R' F'"],
    "01021010": [39, "U' R' U U R R U U R U' R' R' F' U F R U' R' F R R F' U'"],
    "01020101": [40, "F U U R' U' R' R' F R F' R R U R U U F' U U"],
    "00211100": [41, "R R U U R' R' F F R U' R' U R R U U R' U R' R' F' R F' U'"],
    "00210110": [42, "U F' U R' F R R U U R' U F' U R' F R R U U R' U'"],
    "00210011": [43, "U U F F R U' R F' R F R R U R' F F U' R' U R U"],
    "00211001": [44, "U' R U U R' R' F R F' R U U R' F U R U' R' F' U U"],
    "00211010": [45, "F' U F R' U' R' U U R R U' R U' R' R' F R R F' R R U'"],
    "00210101": [46, "U' F R U R' R' F R F' R U' R' U R U' R' F'"],
    "00000101": [57, "U U R R U' R' U' R' U R F R U R R U' F' R U R'"],
}


def setup_turns(route):
    word = path(route.opening.centres, bool(route.opening.before_x))
    return tuple(({"x": "x'", "x'": "x"}.get(t, t) for t in word))


def orientation(q):
    return canonical(q.co[:4], q.eo[:4])


def oll_number(route):
    if route.oll:
        return LAST_LAYER[orientation(effect(invert(route.oll)))][0]
    return None


def last_layer(q, centres):
    key = orientation(q)
    formula = "" if key == "00000000" else LAST_LAYER[key][1]
    for auf in ALIGN:
        word = clean_alignments(auf + " " + formula)
        post = stickers(advance(q, word))
        if check_stage(post, "D", "OLL"):
            name, alg = choose(post)
            return Solution(Bottom(centres, "", "", ""), (), word, alg, name)
    raise ValueError("Missing last layer orientation")


@lru_cache(None)
def transfer(pref, rolled):
    return sum((900 if a[0] == "x" else 1100 for a in path(pref, rolled)))


def stage_plan(q, pref, mixed, fixed):
    if not any(q.eo) and all((q.ep[i] == i for i in range(4, 8))):
        z = encode(q)
        start = [(0, 0, z, "R", (), Bottom(pref, "", "", ""))]
    else:
        start = openings(q, pref, 38, 72, mixed)
    if not start:
        return None
    done = expand(start, 540, 10, True)
    endgame = not any(q.eo) and slots(encode(q)).bit_count() >= 3
    best = None
    short = nsmallest(120, done.items(), key=lambda x: x[1][0])
    for (z, side), (fee, chain, bottom) in short:
        cost = fee + (0 if fixed else transfer(pref, bool(bottom.before_x)))
        if best and cost > best[0]:
            continue
        for oll, name, pll in top(z):
            skipped = int(not oll) + int(name == "AUF")
            if not chain and (not endgame):
                skipped += 1
            if chain and oll and (chain[-1][1].split()[-1] == opposite(oll.split()[0])):
                continue
            penalty = (0 if endgame else 60000) * skipped
            rank = cost + penalty + 15 * len(oll.split()) + 65 * pll.count("F") + 90 * ("F" in pll)
            result = (rank, Solution(bottom, chain, oll, pll, name))
            if best is None or result < best:
                best = result
    return best


def select(state, fixed=None, race=False):
    q = from_stickers(state)
    if race and (not check_stage(state, "D", "F2L")):
        return cross_select(state, fixed=fixed, allow_left=True)
    if check_stage(state, "D", "F2L") and fixed in (None, ORDER):
        route = last_layer(q, ORDER)
        return (len(route.tokens()) * 330, route)
    if not fixed:
        for f in ORDER:
            for token in (f, f + "'", f + " " + f):
                if stickers(advance(q, token)) == SOLVED:
                    order = min((v for v in views() if v[1] == f), key=lambda v: (transfer(v, False), v))
                    word = views()[order].relative(token)
                    return (
                        330 * len(word.split()) + transfer(order, False),
                        Solution(Bottom(order, "", word, ""), (), "", "", "AUF"),
                    )
    frames = []
    for pref, v in sorted(views().items()):
        if fixed and fixed != pref:
            continue
        image = v.observe(state)
        if not fixed and check_stage(image, "D", "F2L"):
            r = last_layer(from_stickers(image), pref)
            return (len(r.tokens()) * 330 + transfer(pref, False), r)
        rank = min(transfer(pref, False), transfer(pref, True))
        frames.append((rank, pref, from_stickers(image)))
    frames.sort(key=lambda v: v[:2])
    for mixed in (False, True):
        best = None
        for distance, pref, cubies in frames:
            if not fixed and distance > 1100 and best and (best[0] < 60000):
                break
            item = stage_plan(cubies, pref, mixed, fixed)
            if item and (not best or item < best):
                best = item
        if best:
            return best
    return slot_select(state, fixed=fixed)


# handskills/flow_solve.py


def active_flicks(route):
    hand = "R"
    for grip, word in grip_groups(route.opening.orient_edges):
        if grip == "inset":
            hand = next((t[0] for t in reversed(word.split()) if t[0] in "RL"))
        else:
            hand = "R"
    for t in route.opening.sides.split():
        if t[0] in "RL":
            hand = t[0]
    result = []
    for name, word in route.slots:
        tokens = word.split()
        j = 0
        while j < len(tokens):
            face = tokens[j][0]
            if face in "RL":
                hand = face
            elif tokens[j : j + 2] == ["U", "U"] and hand == "L":
                tokens[j : j + 2] = ["U'", "U'"]
                j += 1
            j += 1
        result.append((name, " ".join(tokens)))
    return route._replace(slots=tuple(result))


if __name__ == "__main__":
    import json, sys

    state = sys.argv[1] if len(sys.argv) > 1 else "RBBFURLUBLDUBRBULLBLDLFRDDFFFRBDDFFFBRURLFLDRRLDUBUUUD"
    score, route = select(state)
    assert stickers(advance(from_stickers(state), route.original())) == SOLVED
    print(
        json.dumps(
            dict(
                score=score,
                turns=len(route.tokens()),
                original=route.original(),
                centres=route.opening.centres,
                setup=setup_turns(route),
                hand=active_flicks(route).hand(),
                stages=route.segments(),
                pll=route.pll_case,
            ),
            indent=2,
        )
    )
