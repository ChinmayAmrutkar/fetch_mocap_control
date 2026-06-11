# fetch_mocap_control

MoCap-only version of the Fetch HRI control workspace.

This package keeps the same teleoperation pipeline:

```bash
joystick/keyboard -> cmd_delay -> admittance_controller -> safety_controller
```

It removes the AMCL, map server, GMapping, map saving, and map calibration
parts. The logger writes only the `A_mocap` CSV stream.

## Launch MoCap Logger

```bash
roslaunch fetch_mocap_control mocap_logger.launch rigid_body:=Fetch8 log_prefix:=TRIAL_TEST
```

## Launch Teleop

```bash
roslaunch fetch_mocap_control teleop.launch input_device:=joystick delay_time:=0.25 control_scheme:=arcade
```

## Run Trial Wizard

```bash
rosrun fetch_mocap_control run_trial.py
```

The experiment wizard uses fixed MoCap goal coordinates:

```text
EASY: x=0.91, y=-1.23
MED:  x=1.25, y= 1.13
HARD: x=1.25, y= 1.13
```

The goal marker is not needed when running through the wizard.

## Output Log

The logger keeps the original log directory and `A_mocap` file naming style:

```text
/home/fetchuser/chinmay/fetch_control_ws/logs/<prefix>_A_mocap_<timestamp>.csv
```

CSV columns:

```text
Time_Sec, Input_JX, Input_JY, Event_Msg,
MoCap_X, MoCap_Y, MoCap_Z, MoCap_Theta,
Vel_Lin_Raw, Vel_Ang_Raw, Vel_Lin_Smooth, Vel_Ang_Smooth
```
