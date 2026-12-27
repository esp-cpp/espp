# Collision Example

This example shows the `collision` component:

1. **In the plane**: an arm turns toward a bracket, whose outline is kept in
   flash, until they are less than 10 mm apart: a limit checked in each step with
   a hint, then the distance and the nearest points.
2. **In space**: a seat that swivels on a base that is tilted, and a post beside
   it: how far apart they are as it turns.
3. **A shape of your own**: a wheel, and how far it is over the floor.
4. **In each other**: a crate that fell into the ground, how deep it is, and the
   shortest way out.
5. **On each other**: a crate that lies on another one, and all the places where they
   touch.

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
I: === In the plane ===
I: at 181 deg they are 9.7 mm apart
I: the nearest points: (0.079, 0.174) and (0.086, 0.181)
I: === In space ===
I: swivelled 0 deg: 60.2 mm apart
I: swivelled 15 deg: 51.2 mm apart
I: swivelled 30 deg: 24.4 mm apart
I: swivelled 45 deg: -17.6 mm apart
I: the wheel is 10.0 mm over the floor
I: === In each other ===
I: the crate is 41.5 mm in the ground, at (0.408, 0.000)
I: moved to a height of 0.342 m: 0.0 mm apart
I: === On each other ===
I: 1.0 mm in each other at (0.240, 0.250, -0.170)
I: 1.0 mm in each other at (-0.004, 0.250, 0.240)
I: 1.0 mm in each other at (-0.108, 0.250, -0.043)
I: 1.0 mm in each other at (0.240, 0.250, 0.240)
I: Collision example complete!
```
