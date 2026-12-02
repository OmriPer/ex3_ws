Submission date: 22.12.26 (23:59)
# Prerequisites
make sure argos3 is installed:
```sh
argos3 -q all
```
the expected output is a printout of all available plugins (there are a lot).
- if argos isn't installed - refer to https://github.com/OmriPer/pipuck_sim/blob/main/docs/installation.md

# Exercise Instructions
**Escape the room.** The goal is often inside a room whose door is locked. Somewhere in the arena there is a key: when the robot stands on the key, the door opens.

The catch:
- The goal and the key send **the same signal**. Your robot receives two beacons and does not know which one is the goal and which one is the key.
- Your robot does not know whether the door is locked. In some arenas it is open from the start.
- Your robot has **no position sensor**. It knows only what the two beacons and its rangefinders tell it.

Write the escape twice: once with **Bug1** (in `controller_bug1`) and once with **Bug2** (in `controller_bug2`), as in Tutorial 7.

## The rules of the game
- **Using the key:** the robot's centre stays **within 5 cm of the key, slower than 1 cm/s, for 2 seconds** in a row. The door disappears.
- **Escaping:** the same, at the goal. The run ends there.
- The run **fails** if the robot has not escaped after **15 minutes** (simulated time), or if it moves less than 2 cm in a whole minute (stuck).

In the test arenas the robot can always escape: the key can always be reached, and the goal can be reached once the door is open.

If your robot heads for a beacon it cannot reach, it must **find that out** and not drive around the obstacle forever. Both Bug1 and Bug2 can tell when the goal cannot be reached.

LEDs:
- **Blue** while going towards a beacon.
- **Yellow** while following an obstacle.
- **Green** while standing on a beacon.

You choose the side the robot turns to at the hit point.

# Sensors and actuators
- **Beacons** `Beacons()[0]` and `Beacons()[1]`: your controller inherits them from `CBeaconsEquipped` (the starting code already does; keep it). Each has:
  - `Distance`: from the centre of the robot to the beacon, in meters;
  - `Bearing`: the direction of the beacon relative to the robot's front, counter-clockwise positive (left is positive), in $[-\pi, \pi]$.

  The signal passes through walls. Beacon 0 stays the same beacon for the whole run, but which of the two is beacon 0 changes between runs. See `sensors/beacons.hpp`; **don't modify it**.
- **Rangefinders** `m_pcRangefinders`: 8 of them around the robot, each giving a distance in meters, up to **0.3** (30 cm). Their labels, seen from above, with the robot's front up:
  ```
              7   0
           6         1
          5           2
             4     3
  ```
  Read them with `m_pcRangefinders->Visit([&](const CCI_PiPuckRangefindersSensor::SInterface& s) { ... s.Label ... s.Proximity ... });`
- **The clock** `m_pcSystem->GetTime()`, in seconds.
- **Actuators**: the wheels `m_pcWheels` and the LEDs `m_pcColoredLEDs`.

Don't add sensors to the robot, don't read the arena files, and don't access the simulator (`CSimulator`, the space, or the loop functions) from your controller.

# The arenas
An arena is a text file (`.map`), one item per line, all in meters. `#` starts a comment.
```
arena  x0 y0 width height     the free area: (x0, y0) is its lower-left corner; walls are added around it
start  x y heading            where the robot starts; heading in degrees, counter-clockwise from +x
goal   x y                    the goal
key    x y                    the key
box    cx cy width height     an obstacle: its centre and its size (boxes are not rotated)
door   cx cy width height     a box that disappears when the key is used; "open" at the end: no door from the start
```
`arenas/` has five examples. Write your own to test with: `./check.sh` runs every `.map` file in `arenas/`.

Every arena must follow these rules (`loop_functions/arena_rules.hpp`); the run stops at once on an arena that breaks one, and says which:
- The free area stays inside $-1.6 \le x, y \le 1.6$, and is at least 60 cm wide and high.
- One start, one goal, one key, at most one door, at most 40 boxes. Boxes are at least 2 cm thick and stay inside the free area.
- **Two obstacles (boxes, the door or the walls) either touch, or are at least 30 cm apart.** So every gap the robot can try to pass is at least 30 cm wide.
- The start, the goal and the key are at least 15 cm from every obstacle, and at least 30 cm from each other.

The test arenas follow the same rules, and their doors are at least 50 cm wide.

# Work Space Structure
The `ex3_ws` Repository - https://github.com/OmriPer/ex3_ws
- **`controllers/`**: your Bug1 and Bug2. Add your source files to `controllers/CMakeLists.txt`.
- **`arenas/`**: example arenas; add your own.
- **`sensors/`**: the beacon receiver.
- **`loop_functions/`**: the referee, the arena files and their rules.
- **`check.sh`**: the self test.

You only need to write code under `controllers/` (and arenas under `arenas/`, if you like). \
**Don't modify** any other directory, or `check.sh`. The tests use their own copies.

# Self Test
Compile:
```sh
./compile_ws.sh
```
Run your Bug1 and Bug2 on every arena in `arenas/`, each twice (once with the key as beacon 0, once with the goal as beacon 0):
```sh
./check.sh
```
Watch one run in the ARGoS window, or run it without the window and print only the result:
```sh
./check.sh watch bug1 arenas/locked_room.map
./check.sh run bug2 arenas/key_first.map goal_first
```
The last argument (optional) is the beacon order: `key_first`, `goal_first` or `random`.

The window draws the two beacons the same way, as cyan rings (the 5 cm where standing counts). The key's ring fills when the key is used, the goal's when the robot escapes. The robot's path is drawn in the color of its LEDs.

# Grading
| Part | Weight |
|---|---|
| Bug1 escapes the test arenas | 40% |
| Bug2 escapes the test arenas | 40% |
| The LEDs, tidy and documented code | 20% |

Each of your controllers runs on arenas you have not seen, with both beacon orders. A run counts if the robot escapes.

# Rules
1. Make sure your code is tidy and well-documented.
2. Make sure your ID is written at the top of any file you modify.
3. Name any source you used in a README file.

# Files to submit
1. Your project in the same structure as `ex3_ws` (*zipped*).
2. A README file with your ID, and a list of any external source you used.
3. **Do not submit any executable files, or any files that can be regenerated** (for example the `build/` directory).
