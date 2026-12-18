#!/usr/bin/env python3
"""PICO rigid OpenXR controller transport entry."""
import rospy
from pico_input.rigid import run


def main():
    rospy.init_node("pico_rigid_monitor")
    run()


if __name__ == "__main__":
    main()
