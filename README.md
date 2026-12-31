# Snake-arm robot that explores a closed vessel

A slender robot with 18 links is pushed through a small port into a tank it has never seen. It maps the inside with a camera in its head, threads itself through holes in two plates, and never lets any part of its body touch a wall. All in simulation, in MATLAB with a small physics engine in C.

![Exploration](results/snake.gif)

| Inner surface seen after 25 m of head travel | Vessel 1 | Vessel 2 |
|---|---|---|
| **Go where most new surface per metre is expected** | **73 %** | **76 %** |
| Go to the nearest new view | 52 % | 54 % |
| Push straight ahead, like a stiff borescope | 5 % | 6 % |
| Most that can be seen at all, map known | about 86 % | about 90 % |

![Map and progress](results/exploration.png)

## The key idea

The body slides along the path of its own head. So any curve that is wide enough everywhere is a safe movement for the whole robot, and pulling back along it is safe too. The planner therefore grows a tree of all gentle curves that start at the port and run through space already known to be free. To reach another branch, the robot pulls back to the fork and pushes on from there.

One round: take a depth picture, update the map, grow the tree, estimate what each reachable pose would show, go to the best one.

## Holding the shape against gravity

The arm sticks out up to 1.3 m from its first joint. The controller's masses are deliberately 10 % wrong.

| Controller, vessel 1 | Head error, mean / largest | Smallest gap to the wall |
|---|---|---|
| **Full model (computed torque)** | **2.3 / 2.4 mm** | **9.6 mm** |
| Joint springs plus gravity | 26 / 57 mm | touches it |
| Joint springs only | 256 / 584 mm | touches it |

The largest joint torque is 18 Nm of 25 available. Vessel 2 gives the same picture.

## Checks

| Check | Result |
|---|---|
| Joint forces against Robotics System Toolbox, random branched robot | equal to 2e-16 |
| Energy and momentum in free flight | kept to 9e-6 |
| First joint's torque against a hand calculation | equal |
| Gap between the straight links and the curved path, 50 far poses | at most 4.7 mm, 10 mm allowed |
| Smallest gap to the wall in those poses | 5 mm |
| Map cells marked solid far from any wall | 0.02 % |

## Run it

MATLAB R2019b with Robotics System, Image Processing and Statistics toolboxes. The compiled engine for 64-bit Windows is included. Elsewhere, or to rebuild it, run `mex rbd.c`.

```matlab
run_tests           % 1 min
run_study           % exploration of both vessels, 6 min
run_control         % three controllers, 3 min
plot_results(true)  % figure and animation
```

`explore.m` is the exploration, `grow_tree.m` the planner, `body_pose.m` the joint angles, `rbd.c` the physics.

## Limits

- The camera and the ring of short-range sensors are simple: exact position, 4 mm noise, no glare or dust. A real robot must also estimate where its head is.
- Contact is treated as failure and not simulated.
- The joints have ideal drives with friction. Cables or air muscles, which real snake arms often use, are not modelled.
- The challenge suggests Simscape Multibody. I wrote the dynamics myself and checked them against Robotics System Toolbox instead.
- "Most that can be seen" comes from 1,200 random poses, so the true limit is a little higher.

## Licence

MIT. The idea comes from the MathWorks Challenge Projects list (project 224). This is an independent implementation.
