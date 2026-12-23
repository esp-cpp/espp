# Linkage Example

This example shows the `linkage` component:

1. **Five-bar**: a seat lift (two cranks, the seat on one arm's distal bar):
   the crank angles for a seat position (inverse kinematics) and the seat
   position back from them (forward), the crank torques that hold a load
   there, the crank speeds that raise the seat at 20 mm/s, how well-conditioned
   the pose is, and every assembly that reaches the position, with the
   configured one marked.
2. **Four-bar**: a wheel on a swing arm lifted by a crank, from its joints as
   drawn in one pose: the crank angle for a wheel height, the crank torque that
   holds a load there, how far a degree of the crank moves the wheel, and its
   transmission angle.
3. **Joint map**: a geared, inverted crank whose travel crosses 180 degrees,
   mapped between its motor's angle and the crank's without a wrap at the
   travel's middle, and the motor torque for a torque on the crank.
4. **Workspace**: what the seat lift's pins, a bracket on its frame and its
   drives leave of its reach: whether it may move straight down and up, what
   stops it and where, and how it gets back in when it is found outside.

## How to use example

### Build and Flash

Build the project and flash it to the board, then run monitor tool to view serial output:

```
idf.py -p PORT flash monitor
```

(Replace PORT with the name of the serial port to use.)

(To exit the serial monitor, type ``Ctrl-]``.)

See the Getting Started Guide for full steps to configure and use ESP-IDF to build projects.

## Example Output

```
I: === Five-bar ===
I: inverse: q_a 14.03 deg, q_b 168.88 deg
I: forward: tool (0.0660, 0.2085) m
I: holding 2000 N: tau_a 427.6 N m, tau_b -528.8 N m
I: rising 20 mm/s: q_a 0.046 rad/s, q_b -0.038 rad/s
I: condition number 1.81
I: (0, 1) m reachable: false
I: assembly: knee A ccw, knee B cw, joint right (configured)
I: assembly: knee A ccw, knee B ccw, joint left
I: assembly: knee A cw, knee B cw, joint left
I: assembly: knee A cw, knee B ccw, joint right
I: === Four-bar ===
I: inverse: q 77.77 deg, wheel (-0.4634, 0.1500) m
I: holding 500 N: -35.3 N m
I: wheel height: -1.23 mm per degree of the crank
I: transmission 0.90
I: 300 mm up reachable: false
I: === Joint map ===
I: link -170 deg -> motor -360.0 deg
I: motor 360 deg -> link 170.0 deg
I: link 0 deg inside the travel: false
I: 180 N m on the link -> motor -5.0 N m
I: === Workspace ===
I: usable: true
I: down to 150 mm: no, bar to bracket at 210 mm
I: up to 500 mm: yes
I: found at 190 mm: bar to bracket
I:   up to 250 mm: true
I:   down to 185 mm: false
I: Linkage example complete!
```
