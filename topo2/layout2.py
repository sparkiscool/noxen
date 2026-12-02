"""topo2.Layout2: the original engine's Layout with the objective rebuilt around the real load cases.

What changes (everything else, the filters, the robust eroded / nominal / dilated fields, MMA, the built hold, the no-cavity
row, the build and every gate, is the original engine's code, imported unchanged):

1. The objective is the p-mean of the REAL load cases' compliances only. The original adds 3 force + 3 moment "tie" cases
   for every drawn body (30 on motor_mount next to its 9 real cases), and its own notes measure the ties at 92-96 % of the
   objective (topo/README.md, built hold). The optimiser then spends the mass budget stiffening artificial unit loads on the
   pads instead of the flight, crash and handling cases.
2. The job the ties did (every pad, boss and socket must join the part through material that survives the gate's erosion)
   becomes one constraint row: virtual-temperature connectivity (topo2/connect.py) on the eroded design, the realization the
   gate checks. One scalar solve replaces 6 elastic cases per body.
"""
import numpy as np

from topo.layout import Layout, Settings


class Layout2(Layout):
    conn_ratio = 30.0     # limit on the connectivity measure (x its value with the whole design solid); set per run
    conn_ks = 1e-3
    conn_p = 8.0
    local_key = "bolt"
    local_w = 0.0

    # ---------------------------------------------------------------- cases: real only, bodies kept for connectivity
    def _cases(self):
        super()._cases()
        nb = self.nbody
        sizes = {b: int((self.body_lab == b).sum()) for b in range(1, nb + 1)}
        bodies = [b for b in sizes if sizes[b] >= self.s.tie_min_cells]
        n_tie = len(self.cases) - self.n_real
        self.cases = self.cases[:self.n_real]
        for k in ("_gate", "_hub"):
            self.supports.pop(k, None)
        main = max({c.support for c in self.cases}, key=lambda s_: sum(c.support == s_ for c in self.cases))
        fixed_n = self.part.supports[main].any(1).reshape(self.part.nshape)
        held = [b for b in bodies if (self._node_mask(self.body_lab == b) & fixed_n).any()]
        free = [b for b in bodies if b not in held]
        self.conn_hub = max(free, key=sizes.get) if free else (max(held, key=sizes.get) if held else None)
        self.conn_src = [b for b in bodies if b != self.conn_hub]
        self.connect = None
        self.conn_last = None
        # local fastener cases (a bolt's pull or shear) are tiny loads on a few cells: their solid compliance is so
        # small that, once the ties are gone, they lead the normalised p-mean and the part goes soft in flight and
        # crash. Their strength is still held by the built hold's strength rows; only their stiffness weight drops.
        loc = [c for c in self.cases if self.local_key in c.name.lower()]
        if loc and len(loc) < len(self.cases) and self.local_w != 1.0:
            for c in loc:
                c.w = c.w * self.local_w
            self.log(f"topo2: {len(loc)} local '{self.local_key}' cases weighted x{self.local_w} in the objective "
                     f"(strength rows unchanged)")
        self.log(f"topo2: {n_tie} tie cases dropped; {len(self.conn_src)} drawn bodies held to body {self.conn_hub} by the "
                 f"connectivity row instead (limit {self.conn_ratio} x the all-solid measure)")

    # ---------------------------------------------------------------- one more MMA row: connectivity
    def _hold_rows(self):
        return super()._hold_rows() + 1

    def _conn_setup(self):
        from .connect import Connect
        ins = getattr(self.part, "insert_cells", np.zeros(self.nel, bool))
        active = ~self.void
        self.connect = Connect(self.shape, self.h, active, [self.body_lab == b for b in self.conn_src],
                               self.body_lab == self.conn_hub, ks=self.conn_ks, p=self.conn_p, log=self.log)
        self._conn_ins = ins

    def connectivity(self, f, need_grad=True):
        """(value, d value / dx) of the row measure / conn_ratio - 1 <= 0 on the eroded design (the gate realization where
        thin held bodies count by their cover)"""
        if not self.conn_src:
            return -1.0, np.zeros(self.nd)
        if self.connect is None:
            self._conn_setup()
        use_g = f.get("rho_g") is not None
        rho = (f["rho_g"] if use_g else f["rho_e"]).copy()
        rho[self._conn_ins] = 0.0                       # rods are bonded in after printing: they join nothing
        val, d = self.connect.measure(rho, need_grad=need_grad)
        self.conn_last = float(val)
        self._conn_n = getattr(self, "_conn_n", 0) + 1
        if self._conn_n % 5 == 1:
            worst = int(np.argmax(self.connect.last_bodies))
            self.log(f"topo2: connectivity {val:.2f} (limit {self.conn_ratio}); hottest body {self.conn_src[worst]} at "
                     f"{self.connect.last_bodies[worst]:.2f}")
        if not need_grad:
            return float(val / self.conn_ratio - 1.0), None
        d[self._conn_ins] = 0.0
        g = (np.zeros(self.nel), d) if use_g else d
        return float(val / self.conn_ratio - 1.0), self.grad_eroded(f, g) / self.conn_ratio

    def _hold_constraints(self, f, comp, U):
        fv, dg = super()._hold_constraints(f, comp, U)
        nb = Layout._hold_rows(self)                     # before the hold starts the base pads to _hold_rows(), ours included
        fv, dg = list(fv)[:nb], list(dg)[:nb]
        v, d = self.connectivity(f)
        return list(fv) + [v], list(dg) + [d]

    def _hold_log(self):
        base = super()._hold_log() if self.hold is not None else ""
        return f"{base} conn {self.conn_last:.2f}" if self.conn_last is not None else base

    def meta(self):
        m = super().meta()
        m.update(engine2="topo2", conn_ratio=self.conn_ratio, conn_last=self.conn_last, conn_bodies=len(self.conn_src),
                 conn_hub=self.conn_hub)
        return m
