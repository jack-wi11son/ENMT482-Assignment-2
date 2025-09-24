#*****************************************************************************
#
#   Module:         robot1Tas.py
#   Project:        UC-02-2024 Coffee Cart Modifications
#
#   Repository:     robodk_stations 
#   Target:         N/A 
#
#   Author:         Rodney Elliott
#   Date:           19 June 2025 
#
#   Description:    Example code showing basic use of the RoboDK Python API.
#
#*****************************************************************************
#
#   Copyright:      (C) 2025 Rodney Elliott
#
#   This file is part of Coffee Cart Modifications.
#
#   Coffee Cart Modifications is free software: you can redistribute it and/or
#   modify it under the terms of the GNU General Public License as published by
#   the Free Software Foundation, either version 3 of the license, or (at your
#   option) any later version.
#
#   Coffee Cart Modifications is distributed in the hope that it will be useful,
#   but WITHOUT ANY WARRANTY; without even the implied warranty of
#   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General
#   Public License for more details.
#
#   You should of received a copy of the GNU General Public License along with
#   Coffee Cart Modifications. If not, see <https://www.gnu.org/licenses/>.
#
#*****************************************************************************

#*****************************************************************************
#   Doxygen file documentation
#*****************************************************************************

##
#   @file robodk_basics.py
#
#   @brief Example code showing basic use of the RoboDK Python API.
#
#   __robodk_basics__ provides a basic Python framework that students may use
#   as a starting point for their manipulator assignment.

#*****************************************************************************
#   Modules
#*****************************************************************************

##
#   @package time
#
#   The _time_ package provides various time-related functions. The only one of
#   interest here is `sleep`.
from time import sleep

##
#   @package robolink
#
#   The _robodk_ package is the distributed entry point of the RoboDK Python
#   API. It is the common parent of all sub-packages and modules that
#   constitute the Python API.
#
#   The _robolink_ sub-module is the bridge between RoboDK and Python. Items in
#   the RoboDK station tree (robots, tools, frames, programs, ...) are able to
#   be retrieved using various methods from the `Robolink()` object.
from robodk.robolink import *
from robodk.robomath import Mat

##
#   @package tools
#
#   The _tools_ module contains methods to interact with tools and fixtures.
import tools

import pandas as pd

import numpy as np

from dataclasses import dataclass

#*****************************************************************************
#   Code 
#*****************************************************************************

##
#   @brief Create a link between RoboDK and Python.
#
#   After creating a `Robolink()` object, items within the RoboDK station tree
#   are able to be retrieved by name, item type, or both.
RDK = Robolink()

# RoboDK supports a number of run modes.
#
# | Name                              | Value | Description                                                                          |
# | --------------------------------- | ----- |------------------------------------------------------------------------------------- |
# | RUNMODE_SIMULATE                  | 1     | Performs the simulation moving the robot (default)                                   |
# | RUNMODE_QUICKVALIDATE             | 2     | Performs a quick check to validate the robot movements                               |
# | RUNMODE_MAKE_ROBOTPROG            | 3     | Makes the robot program                                                              |
# | RUNMODE_MAKE_ROBOTPROG_AND_UPLOAD | 4     | Makes the robot program and updates it to the robot                                  |
# | RUNMODE_MAKE_ROBOTPROG_AND_START  | 5     | Makes the robot program and starts it on the robot (independently from the PC)        |
# | RUNMODE_RUN_ROBOT                 | 6     | Moves the real robot from the PC (PC is the client, the robot behaves like a server) |
#
# Of these, only `RUNMODE_SIMULATE` and `RUNMODE_RUN_ROBOT` are currently
# supported, with the former being referred to in the UC-02-2024 documentation
# as running _offline_ (simulation only), and the later as _online_ (motion of
# virtual and physical robots synchronised).
RDK.setRunMode(RUNMODE_SIMULATE)

##
#   @brief Get the robot item by name.
#
#   Note that in this and all subsequent calls to the `Item()` method, both the
#   item `name` and item `type` arguments are used. Providing that all item
#   names within the RoboDK station tree are unique, the second argument is
#   optional. However it is used here out of an abundance of caution and to
#   serve as a visual reminder as to the nature of the object that is being
#   referenced.
UR5 = RDK.Item("UR5", ITEM_TYPE_ROBOT)

##  Tools class instance.
tls = tools.Tools(RDK)


#import points
pointsList = pd.read_excel(r"./points.xlsx", sheet_name="robot_1")

# Make 3d point class
@dataclass
class point:
    x: float
    y: float
    z: float

    def __add__(self, other: "point") -> "point":
        return point(self.x + other.x, self.y + other.y, self.z + other.z)

    def __sub__(self, other: "point") -> "point":
        return point(self.x - other.x, self.y - other.y, self.z - other.z)

    def __mul__(self, scalar: float) -> "point":
        """Scale by a scalar."""
        return point(self.x * scalar, self.y * scalar, self.z * scalar)

    def __truediv__(self, scalar: float) -> "point":
        """Divide by a scalar."""
        return point(self.x / scalar, self.y / scalar, self.z / scalar)


##########################################################################
## Find transformation matrices and target poses
##########################################################################

# points from excel sheet
cupDispFrame_world = point(*pointsList.loc[1-1, ['X','Y','Z']])
cupDispFastener_world = point(*pointsList.loc[2-1, ['X','Y','Z']])
cupDispFastener_local = point(*pointsList.loc[17-1, ['X','Y','Z']])
mazzerToolDistance = pointsList.loc[50, 'Z']

cupDispShut_local = point(*pointsList.loc[19-1, ['X','Y','Z']])
cupDispOpen_local = point(*pointsList.loc[18-1, ['X','Y','Z']])
print("cupDispFrame_world.x:", cupDispFrame_world.x)

cupDispReferenceFrameToFastener = cupDispFastener_world - cupDispFrame_world
theta_prime = np.arctan2(cupDispReferenceFrameToFastener.x, cupDispReferenceFrameToFastener.y)
theta_prime_degrees = np.rad2deg(theta_prime)
print("theta_prime", theta_prime)
print("theta_prime_degrees", theta_prime_degrees)

# UR5 frame (world) to Cup Dispenser frame
UR_T_CD = Mat([
    [0, 0, -1, cupDispFrame_world.x],
    [0,  1, 0, cupDispFrame_world.y],
    [1, 0, 0, cupDispFrame_world.z],
    [0, 0, 0, 1]
])

# Cup Dispenser to Fastener (Not used)
CD_T_FS = Mat([
    [1, 0, 0, cupDispFastener_local.x],
    [0, 1, 0, cupDispFastener_local.y],
    [0, 0, 1, cupDispFastener_local.z],
    [0, 0, 0, 1]
])

# Cup Dispenser to Shut postion and Open position
CD_T_SHUT = Mat([
    [1, 0, 0, cupDispShut_local.x],
    [0, 1, 0, cupDispShut_local.y],
    [0, 0, 1, cupDispShut_local.z - 2], # a little gap
    [0, 0, 0, 1]
])
CD_T_OPEN = Mat([
    [1, 0, 0, cupDispOpen_local.x],
    [0, 1, 0, cupDispOpen_local.y],
    [0, 0, 1, cupDispOpen_local.z - 3],
    [0, 0,  0, 1]
])

# Tool Centre Point to Mazzer Tool Tip (inculdes 50 degree offset)
# The x-asix dones not align with the TCP x-axis
theta = np.deg2rad(-50)
TCP_T_MTT = Mat([
    [np.cos(theta), -np.sin(theta), 0, 0],
    [np.sin(theta),  np.cos(theta), 0, 0],
    [0, 0, 1, mazzerToolDistance],
    [0, 0, 0, 1]
])


# final transformation matrix + move call
UR_T_SHUT = UR_T_CD * CD_T_SHUT * TCP_T_MTT.inv()

# open cup
UR_T_OPEN = UR_T_CD * CD_T_OPEN * TCP_T_MTT.inv()




##########################################################################
##########################################################################

# Initialize RoboDK and get the robot
RDK = Robolink()
RDK.setRunMode(RUNMODE_SIMULATE)
UR5 = RDK.Item("UR5", ITEM_TYPE_ROBOT)
tls = tools.Tools(RDK)


##########################################################################
## Tasks
##########################################################################

def taskB():
    # Reset simulation
    robot_program = RDK.Item("Reset_Simulation_L", ITEM_TYPE_PROGRAM)
    robot_program.RunCode()

    # attatch mazzer tool
    tls.mazzer_tool_attach_l_ati()
    time.sleep(1)

    # move home 
    UR5.MoveJ([18.21, -104.08, 61.66, -63.57, -90.0, -207.99], True)
    time.sleep(1)


def taskM():
    # Reset simulation
    robot_program = RDK.Item("Reset_Simulation_L", ITEM_TYPE_PROGRAM)
    robot_program.RunCode()

    # attatch mazzer tool, and then go home
    tls.mazzer_tool_attach_l_ati()
    time.sleep(1)

    # Move to intermidiate point on the way to the cup dispenser
    UR5.MoveJ([18.21, -104.08, 61.66, -63.57, -90.0, -207.99], True)
    time.sleep(1)
    
    UR5.MoveJ([-1.400000, -122.080000, 133.070000, -193.300000, -90.000000, -207.990000], True)
    time.sleep(1)

    UR5.MoveJ([7.226492, -67.173169, 131.934509, -247.104791, -97.617426, -40.2], True)
    time.sleep(1)

    UR5.MoveL(UR_T_SHUT, True)
    time.sleep(1)

    UR5.MoveL(UR_T_OPEN, True)
    # Show_Cup_Dispenser_Open
    robot_program = RDK.Item("Show_Cup_Dispenser_Open", ITEM_TYPE_PROGRAM)
    robot_program.RunCode()
    time.sleep(1)

    # close cup
    UR5.MoveL(UR_T_SHUT, True)
    robot_program = RDK.Item("Show_Cup_Dispenser_Shut", ITEM_TYPE_PROGRAM)
    robot_program.RunCode()
    time.sleep(1)

    # Move up at the end
    UR_T_LIFT = UR_T_SHUT.copy()
    # Add 50 mm to the global Z
    UR_T_LIFT[2, 3] += 50  # row 2 (Z), column 3 (translation)
    UR5.MoveL(UR_T_LIFT, True)
    time.sleep(1)


taskB()
