# The grasp planner against the box grasp (sim, Dec 9)

studies/grasp_bench.py: the robot's tidy in the v11 sim (D435, wrist camera, arm links touching the things), each thing 0.9 m ahead, alone or with a 40 mm cube 12-25 mm beside it. Target: the thing in the bin; first try: picked with one grasp; knocked: the neighbour moved > 2 cm before its own pick and ended outside the bin.

## Alone

| thing | box: in bin | planner: in bin | box: grasps | planner: grasps |
|---|---|---|---|---|
| cube30 | 3/3 | 3/3 | 1.0 | 1.0 |
| cube40 | 2/3 | 3/3 | 1.0 | 1.0 |
| brick | 3/3 | 3/3 | 1.0 | 1.3 |
| crayon | 3/3 | 3/3 | 1.0 | 1.0 |
| marker | 3/3 | 3/3 | 1.0 | 1.0 |
| ball40 | 2/3 | 3/3 | 1.0 | 1.0 |
| cap | 2/3 | 3/3 | 1.3 | 1.0 |
| block | 3/3 | 3/3 | 1.0 | 1.0 |
| ell | 3/3 | 3/3 | 1.0 | 1.0 |
| mug | 2/3 | 1/3 | 1.0 | 1.0 |
| hammer | 3/3 | 3/3 | 1.0 | 1.0 |

## Beside a cube

| thing | box: in bin | planner: in bin | box: grasps | planner: grasps | box: knocked | planner: knocked |
|---|---|---|---|---|---|---|
| cube30 | 3/3 | 3/3 | 2.0 | 2.0 | 0/3 | 0/3 |
| cube40 | 1/3 | 3/3 | 4.3 | 2.0 | 1/3 | 0/3 |
| brick | 3/3 | 3/3 | 2.3 | 2.0 | 0/3 | 0/3 |
| crayon | 3/3 | 3/3 | 2.0 | 2.0 | 0/3 | 0/3 |
| marker | 2/3 | 3/3 | 2.0 | 2.0 | 0/3 | 0/3 |
| ball40 | 3/3 | 3/3 | 2.3 | 2.0 | 0/3 | 0/3 |
| cap | 3/3 | 2/3 | 2.0 | 2.0 | 0/3 | 0/3 |
| block | 3/3 | 3/3 | 2.0 | 2.0 | 0/3 | 0/3 |
| ell | 3/3 | 3/3 | 2.3 | 2.0 | 0/3 | 0/3 |
| mug | 2/3 | 3/3 | 2.3 | 2.0 | 1/3 | 0/3 |
| hammer | 3/3 | 3/3 | 2.0 | 2.0 | 0/3 | 0/3 |

## Totals

Out of the bin: *beside the bin* the task opened over the bin with it, but it ended outside; *grasp* the grasp or the search failed.

| | in bin | out: beside the bin | out: grasp | time (s, mean) |
|---|---|---|---|---|
| box | 58/66 (88%) | 5 | 3 | 63 |
| planner | 63/66 (95%) | 3 | 0 | 57 |
