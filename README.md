# ECE 528/L - Robotics and Embedded Systems with Lab
**CSU Northridge**

**Department of Electrical and Computer Engineering**

## Lab 3: Line Follower

A TI-RSLK MAX robot built on the MSP432P401R LaunchPad follows a black-tape line maze using an 8-channel QTRX reflectance sensor array. An (FSM) steers the motors. The robot drives to the T-intersection, turns around, follows the line back to the start, and stops at the dead end.

### Objectives
1. Introduce line mazes and build a system for a Line Follower robot.
2. Implement a basic FSM and controller to model the robot's behavior.
3. Evaluate the robot's movement as it drives along the line maze course.

### Requirements
* Fully explore the line maze.
* After exploring the T-intersection, return to the starting point and reach the dead end.
* Use periodic tasks only. The main `while` loop must be empty.
* Record a video of a successful run.

### Hardware
* TI MSP432P401R LaunchPad (user LEDs: red LED1 and RGB LED2) with a 48 MHz clock
* TI-RSLK MAX chassis with 6 AA batteries
* 8-Channel QTRX Sensor Array,
* Black tape 

| Peripheral | MSP432 Pins |
|---|---|
| Reflectance sensor outputs 0-7 | P7.0 - P7.7 |
| Reflectance sensor control (even / odd) | P5.3 / P9.2 |
| Motor direction | P5.4, P5.5 |
| Motor enable | P3.6, P3.7 |
| Motor PWM | Timer A0 |

### How It Works
* **Timer A1 (1 ms interrupt):** starts a sensor read every 10 ms and finishes it 1 ms later. Stores the raw 8-bit reading and the calculated line position, and lights the LEDs to show the detected pattern.
* **SysTick (1 ms interrupt):** runs the line-follower FSM and drives the motors.
* **Main loop:** empty. All work happens in the interrupts.

#### FSM States
| State | Action | Transition |
|---|---|---|
| `MOVE_FORWARD` | Both motors forward | Position within ±47 |
| `MOVE_TO_LEFT` | Pivot left | Position ≤ -47 |
| `MOVE_TO_RIGHT` | Pivot right | Position ≥ 47 |
| `TURN_AROUND` | Spin right for at least `TURN_AROUND_MIN_MS`, until the line is centered | 3 consecutive `1111_1111b` readings (incase of false reading) |
| `STOP` | Motors off | Dead end (`0000_0000b`) after the T-intersection has been explored |

#### LED Indicators
| Sensor pattern | Meaning | LED1 | LED2 (RGB) |
|---|---|---|---|
| `0001_1000` | Center | Off | Green |
| `0001_1100` | Slight left of center | Off | Yellow |
| `0011_1000` | Slight right of center | Off | Pink |
| `0000_0001` | Far left | Off | White |
| `1000_0000` | Far right | Off | Sky blue |
| `1111_1000` | Left turn | On | White |
| `0001_1111` | Right turn | On | Sky blue |
| `1111_1111` | T-intersection | Off | Blue |
| `0000_0000` | Dead end | Off | Red |



### Demo Video
_TODO: add a link to the video of the robot completing the maze._

## Pre-Lab Assignment

### 1. `Chassis_Board_LEDs_Init`

```c
void Chassis_Board_LEDs_Init()
{
    // Select the GPIO function for P8.0, P8.5, P8.6, and P8.7
    P8->SEL0 &= ~0xE1;
    P8->SEL1 &= ~0xE1;

    // Configure the pins as outputs
    P8->DIR |= 0xE1;

    // Initialize the outputs to zero
    P8->OUT &= ~0xE1;
}
```

### 2. `Print_Tenth`

```c
void Print_Tenth()
{
    for (int i = 10; i <= 51; i++)
    {
        if ((i % 10) == 0)
        {
            printf("Index %d: Every 10th iteration.\n", i);
        }
        else if ((i % 10) == 1)
        {
            printf("Index %d: Following the 10th iteration.\n", i);
        }
    }
}
```

