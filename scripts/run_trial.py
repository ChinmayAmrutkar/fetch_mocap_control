#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
run_trial.py
------------
Experiment setup wizard for Fetch HRI teleoperation trials using MoCap-only
logging.

This is the single entry point for running any trial -- training or experiment.

WORKFLOW
--------
1. Training session
   - Select any control scheme, delay = 0.0
   - Participant drives the figure-8 course freely
   - Logs are saved with the TRAIN course label in the prefix

2. Experiment trials
   - EASY / MED / HARD course labels x command delay
   - Fixed MoCap goal coordinates are selected from the course label
   - Experimenter chooses order and control scheme each time
   - Supervisor monitors goal using MoCap and logs completion

USAGE
-----
    python run_trial.py

The wizard opens two terminal windows:
  [MoCap Logger]    VRPN + MoCap CSV recorder
  [Teleop Control]  Joystick -> delay -> admittance -> safety

The supervisor runs in this (foreground) terminal for non-training trials.

No AMCL, map server, map files, GMapping, or localization calibration are used.
"""

import os
import sys
import time

# Python 2 compatibility
try:
    input_fn = raw_input
except NameError:
    input_fn = input


EXPERIMENT_COURSES = ["EASY", "MED", "HARD"]

# Fixed MoCap goal locations by course label.
COURSE_GOALS = {
    "EASY": (0.91, -1.23),
    "MED":  (1.25,  1.13),
    "HARD": (1.25,  1.13),
}

# Available delays for experiment trials
EXPERIMENT_DELAYS = [0.125, 0.25, 0.50, 0.75]


# =========================================================
# Helpers
# =========================================================

def header(title):
    print("\n" + "=" * 60)
    print("  " + title)
    print("=" * 60)


def ask_control_scheme():
    print("\nControl scheme:")
    print("  [1] ARCADE  -- Right Stick: forward/back   |  Left Stick: turn")
    print("  [2] TANK    -- Right Stick: all directions  (single stick)")
    while True:
        choice = input_fn("  Select [1/2]: ").strip()
        if choice == "1":
            return "arcade", "ARCADE"
        elif choice == "2":
            return "tank", "TANK"
        else:
            print("  Please enter 1 or 2.")


def ask_rigid_body():
    rb = input_fn("\nOptiTrack rigid body name (default: Fetch8): ").strip()
    return rb if rb else "Fetch8"


def launch_terminal(title, cmd):
    """Open a gnome-terminal window running cmd."""
    full = "gnome-terminal --title='{}' -- bash -c '{}; exec bash'".format(title, cmd)
    os.system(full)


# =========================================================
# Trial runner  (shared by training + experiment)
# =========================================================

def run_trial(pid, scheme_str, ctrl_tag, course, delay, rb_name, is_training):
    log_prefix = "{}_{}_{}_Delay{:.2f}".format(
        pid.upper(), ctrl_tag, course, delay)

    header("TRIAL SUMMARY")
    print("  Participant   : {}".format(pid.upper()))
    print("  Control scheme: {}".format(ctrl_tag))
    print("  Course label  : {}".format(course))
    print("  Delay         : {:.2f} s (one-way)".format(delay))
    print("  Rigid body    : {}".format(rb_name))
    print("  Log prefix    : {}".format(log_prefix))
    if not is_training:
        goal_x, goal_y = COURSE_GOALS[course]
        print("  Goal location : x={:.2f}, y={:.2f}".format(goal_x, goal_y))
    if is_training:
        print("\n  [TRAINING MODE]  Supervisor will NOT be started.")
    print("\n  Camera system : start SEPARATELY on operator display machine")
    print("                  with delay = {:.2f} s".format(delay))

    input_fn("\n>>> Press ENTER to launch <<<")

    # ---- Build launch commands ----------------------------------------

    cmd_mocap = (
        "roslaunch fetch_mocap_control mocap_logger.launch"
        " rigid_body:={rb}"
        " log_prefix:={lp}"
    ).format(
        rb=rb_name,
        lp=log_prefix,
    )

    cmd_teleop = (
        "roslaunch fetch_mocap_control teleop.launch"
        " input_device:=joystick"
        " delay_time:={delay}"
        " control_scheme:={scheme}"
    ).format(
        delay=delay,
        scheme=scheme_str,
    )

    if not is_training:
        goal_x, goal_y = COURSE_GOALS[course]
        cmd_supervisor = (
            "rosrun fetch_mocap_control experiment_supervisor.py"
            " _robot_name:={rb}"
            " _goal_x:={goal_x:.4f}"
            " _goal_y:={goal_y:.4f}"
        ).format(
            rb=rb_name,
            goal_x=goal_x,
            goal_y=goal_y,
        )

    # ---- Launch -----------------------------------------------------------

    print("\n[1/2] Launching MoCap Logger...")
    launch_terminal("MoCap Logger", cmd_mocap)
    time.sleep(5)   # give VRPN/logger time to start publishing

    print("[2/2] Launching Teleop pipeline...")
    launch_terminal("Teleop Control", cmd_teleop)
    time.sleep(2)

    # ---- Supervisor / training wait ---------------------------------------

    if not is_training:
        print("\n" + "=" * 60)
        print("  All systems running. Starting supervisor in this window.")
        print("  Supervisor will use the fixed {} goal location.".format(course))
        print("=" * 60)
        os.system(cmd_supervisor)
    else:
        print("\n" + "=" * 60)
        print("  TRAINING SESSION ACTIVE")
        print("  Participant may drive freely. Press Ctrl+C when done.")
        print("=" * 60)
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            print("\n  Training session ended.")


# =========================================================
# Main wizard
# =========================================================

def main():
    header("FETCH HRI MOCAP EXPERIMENT WIZARD")

    # ------------------------------------------------------------------
    # 1. Participant ID
    # ------------------------------------------------------------------
    pid = input_fn("Participant ID (e.g. P01): ").strip()
    if not pid:
        pid = "P00"

    # ------------------------------------------------------------------
    # 2. Session type
    # ------------------------------------------------------------------
    print("\nSession type:")
    print("  [1] Training  -- figure-8, no delay, no goal supervisor")
    print("  [2] Experiment trial  -- Easy / Med / Hard course label with delay")
    while True:
        session = input_fn("  Select [1/2]: ").strip()
        if session in ("1", "2"):
            break
        print("  Please enter 1 or 2.")

    is_training = (session == "1")

    # ------------------------------------------------------------------
    # 3. Control scheme
    # ------------------------------------------------------------------
    scheme_str, ctrl_tag = ask_control_scheme()

    # ------------------------------------------------------------------
    # 4. Rigid body name (once per session)
    # ------------------------------------------------------------------
    rb_name = ask_rigid_body()

    # ------------------------------------------------------------------
    # TRAINING PATH
    # ------------------------------------------------------------------
    if is_training:
        run_trial(pid, scheme_str, ctrl_tag,
                  course="TRAIN",
                  delay=0.0,
                  rb_name=rb_name,
                  is_training=True)
        return

    # ------------------------------------------------------------------
    # EXPERIMENT PATH
    # ------------------------------------------------------------------

    # --- Course label selection ---
    print("\nSelect course label:")
    for i, course in enumerate(EXPERIMENT_COURSES, 1):
        goal_x, goal_y = COURSE_GOALS[course]
        print("  [{}] {}   goal x={:.2f}, y={:.2f}".format(
            i, course, goal_x, goal_y))

    while True:
        course_choice = input_fn("  Select [1/2/3]: ").strip()
        if course_choice in ("1", "2", "3"):
            break
        print("  Please enter 1, 2, or 3.")

    course = EXPERIMENT_COURSES[int(course_choice) - 1]

    # --- Delay selection ---
    print("\nOne-way command delay:")
    for i, d in enumerate(EXPERIMENT_DELAYS, 1):
        print("  [{}] {:.2f} s".format(i, d))

    while True:
        delay_choice = input_fn("  Select [1/2/3/4]: ").strip()
        if delay_choice in ("1", "2", "3", "4"):
            break
        print("  Please enter 1, 2, 3 or 4")

    delay = EXPERIMENT_DELAYS[int(delay_choice) - 1]

    # --- Run the trial ---
    run_trial(pid, scheme_str, ctrl_tag,
              course=course,
              delay=delay,
              rb_name=rb_name,
              is_training=False)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n\nWizard cancelled.")
