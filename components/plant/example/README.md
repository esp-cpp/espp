# Plant Example

This example closes a PID speed loop around an `espp::Plant` simulating a
brushed DC motor behind a 12 V driver (with a transport delay and a noisy,
quantized speed measurement), prints the step response and its rejection of a
load disturbance as CSV, then steps a second-order plant built from a transfer
function. It needs no hardware.

## How to use example

### Build and Flash

Build the project and flash it to the target, then run monitor tool to view
serial output:

```
idf.py -p PORT flash monitor
```

(Replace PORT with the name of the serial port to use.)

(To exit the serial monitor, type ``Ctrl-]``.)

See the Getting Started Guide for full steps to configure and use ESP-IDF to
build projects.

## Example Output

```
[Plant example/I][0.000]: Starting plant example
% time (s), setpoint (rad/s), speed (rad/s), voltage (V)
0.001, 0.500, 0.0090, 12.000
0.051, 0.500, 0.0250, 12.000
0.101, 0.500, 0.0820, 12.000
0.151, 0.500, 0.1550, 12.000
0.201, 0.500, 0.2310, 12.000
0.251, 0.500, 0.3120, 10.408
0.301, 0.500, 0.3820, 7.945
0.351, 0.500, 0.4380, 5.907
0.401, 0.500, 0.4710, 4.474
0.451, 0.500, 0.4930, 3.537
...
2.001, 0.500, 0.5000, 5.239
2.051, 0.500, 0.4960, 5.201
2.101, 0.500, 0.4910, 5.482
2.151, 0.500, 0.4900, 5.600
2.201, 0.500, 0.4860, 5.799
2.251, 0.500, 0.4890, 6.213
...
2.951, 0.500, 0.4950, 5.943
3.001, 0.500, 0.4980, 6.008
[Plant example/I][0.001]: final speed 0.4989 rad/s (setpoint 0.5)
[Plant example/I][0.001]: second-order step: peak 2.058, final 1.500 (gain 1.5, zeta 0.3: 37% overshoot)
[Plant example/I][0.001]: Plant example complete!
```
