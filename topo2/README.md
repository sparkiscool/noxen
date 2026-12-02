# topo2: a second formulation on the same engine

topo2 is a side-by-side experiment. It reuses everything in `topo/` (grid, FEM,
three-field robust SIMP, MMA, built hold, cavity row, organic finish, solid gate,
strength index) and changes one thing: what the optimizer is asked to make stiff.
Nothing in `topo/`, `parts/` or `tools/` is changed. Results go to `runs_topo2/`.

## What topo2 changes, and why

`topo/` minimises a p-mean (P=6) of compliance over the real load cases plus
"tie" cases: three forces and three moments per drawn body, added so separate
drawn bodies get joined. Its own README says those ties carry 92 to 96% of the
objective. So most of the material budget is spent making the part stiff against
loads it never sees in flight, and the real cases (thrust, yaw, crash, landing,
vibration) get what is left.

topo2 keeps only the real load cases in the objective, and replaces the ties with
one constraint row that only asks for a solid path between drawn bodies:

- Treat the part as a heat conductor: solid conducts, void barely does
  (k = ks + (1 - ks) rho^3, ks = 1e-3).
- Every drawn body except the hub (the biggest body) is a unit heat source.
  The hub is held at temperature 0.
- The measure is a p-mean (p = 8) of each body's mean temperature, divided by
  the same measure for an all-solid part. A disconnected body gets hot
  (ratio in the hundreds); a body with a real load path stays cool.
- Constraint: ratio / conn_ratio - 1 <= 0, with conn_ratio = 20. His built parts
  measure 3 to 12 on this scale, disconnected layouts 545 to 900, so 20 asks for a
  solid path and nothing more.
- It is evaluated on the eroded design (or the gate realisation once the built
  hold starts), so the path survives the thinnest print.

This is the same virtual-temperature idea his `topo/cavity.py` already uses for
"no sealed cavity", pointed at connectivity instead.

## Sources

- Liu, Li, Chen, Tong, Cheng 2015, enclosed-void restriction for additive
  manufacturing by a virtual temperature method, Front Mech Eng 10:126.
- Li, Chen, Liu, Tong 2016, "Structural topology optimization considering
  connectivity constraint", Struct Multidisc Optim 54:971.
- Wang, Lazarov, Sigmund 2011, robust three-field formulation (already in topo/).
- Yago, Cante, Lloberas-Valls, Oliver 2022, "Topology optimization methods for 3D
  structural problems: a comparative study", Arch Comput Methods Eng 29:1525.
  It reports convergence trouble for hard-kill BESO and that shape-derivative
  level set can not open new holes. Neither is a clear win over his SIMP setup,
  so topo2 keeps SIMP and changes the formulation instead of the method.
- Giraldo-Londono and Paulino 2020, "A unified approach for topology optimization
  with local stress constraints", Proc R Soc A 476:20190861. Basis for a later
  "lightest part that meets a stress limit" mode.
- Langelaar 2016, "Topology optimization of 3D self-supporting structures for
  additive manufacturing", Addit Manuf 12:60. Basis for a later overhang filter.

## How to run

    export PYPARDISO_MKL_RT=/usr/local/lib/libmkl_rt.so.3
    python -m topo2.run parts/motor_mount                 # topo2 -> runs_topo2/motor_mount
    python -m topo2.run parts/motor_mount --baseline \
        --out runs_topo2/motor_mount/original             # his engine, same SPEC, same box
    python -m topo2.compare motor_mount                   # repo part vs topo2 part

`compare` voxelises both STLs on the part's own grid, solves the real load cases
with `topo.fem.Solver`, and reports mass, compliance per case, the strength index
(`topo.build.strength`), and overhang area in the best flat print pose
(`tools/prepare_part.orient`, 40 degrees).

## Results

See `runs_topo2/RESULTS.md`.
