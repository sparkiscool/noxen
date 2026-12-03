# topo2 vs your engine, same SPEC, same machine

Your engine rerun here from each part's SPEC, then topo2 on the same SPEC. Stiffness gain is from compliance on the real load cases except local bolt cases (p-mean, P=6, worst case dominates), measured on the voxelised STLs with the same solver. Lower worst index = stronger.

Any direction is the p-mean (8) of the compliance under your engine's tie loads (3 unit forces + 3 unit moments on each free drawn body) over the all-solid value: lower = stiffer against loads nobody modelled.

| part | mass g (yours / topo2) | worst index | stiffness gain | any direction | overhang mm2 | time s |
|---|---|---|---|---|---|---|
| motor_mount | 17.3 / 17.41 | 0.139 / 0.118 | +17% | 16.23 / 13.41 | 334 / 221 | 1720 / 1362 |
| overseer_arm_front_root | 26.22 / 26.23 | 0.271 / 0.139 | +136% | 18.94 / 5.32 | 543 / 843 | 1373 / 805 |
| overseer_arm_rear (robust) | 87.61 / 88.7 | 0.091 / 0.07 | +14% | 8.86 / 6.14 | 3548 / 2985 | 5071 / 4552 |
| overseer_cage_node_13 | 24.09 / 24.1 | 0.205 / 0.161 | +13% | 17.39 / 20.89 | 690 / 676 | 6044 / 5633 |

Stiffness gain by load class:

- motor_mount: flight +16%, misuse +14%, crash +20%, vibration +10%
- overseer_arm_front_root: flight +138%, crash +135%, bolt +1%
- overseer_arm_rear: flight +14%, crash +14%, bolt -5%
- overseer_cage_node_13: crash +13%

Before / after the worst-case row (topo2 without it vs with it):

- overseer_arm_rear: stiffness gain -15% -> +14%, any direction 10.18 -> 6.14 (yours 8.86), worst index 0.07 -> 0.07, mass 87.61 -> 88.7 g
