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
from robodk.robomath import rotz, roty, rotx

##
#   @package tools
#
#   The _tools_ module contains methods to interact with tools and fixtures.
import tools

import pandas as pd

import numpy as np

from dataclasses import dataclass


class point3D:
    def __init__(self, x, y, z): self.x, self.y, self.z = float(x), float(y), float(z)
    def __add__(self, o): return point3D(self.x+o.x, self.y+o.y, self.z+o.z)
    def __sub__(self, o): return point3D(self.x-o.x, self.y-o.y, self.z-o.z)
def RotX(a): 
    c,s = np.cos(a), np.sin(a)
    return Mat([[1,0,0,0],[0,c,-s,0],[0,s,c,0],[0,0,0,1]])
def RotY(a):
    c,s = np.cos(a), np.sin(a)
    return Mat([[c,0,s,0],[0,1,0,0],[-s,0,c,0],[0,0,0,1]])
def RotZ(a):
    c,s = np.cos(a), np.sin(a)
    return Mat([[c,-s,0,0],[s,c,0,0],[0,0,1,0],[0,0,0,1]])
def Trans(x,y,z): 
    return Mat([[1,0,0,x],[0,1,0,y],[0,0,1,z],[0,0,0,1]])
def init_task(): 
    # reuse already-created globals
    return RDK, UR5, tls



# def get_data_points_from_file(_who="Oliver", _where="uni"):
#     # fallback: use the same file you already load elsewhere
#     if _who=="Oliver" and _where=="uni":
#         return pd.read_excel(r"\points.xlsx", sheet_name="robot_1")
#     elif _who=="Sam" and _where=="laptop":
#         return pd.read_excel(r"C:\Code\ENMT482\enmt482_assignment_2\points.xlsx", sheet_name="robot_1")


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

filename = r"C:\Code\ENMT482"
#import points
pointsList = pd.read_excel(fr"{filename}\enmt482_assignment_2\points.xlsx", sheet_name="robot_1")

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

def taskC():
    # === points from excel sheet ===


    # initialise the robot
    RDK, UR5, tls = init_task()

    # attach mazzer tool, then small pause
    tls.mazzer_tool_attach_l_ati()
    sleep(1)

    mazzerOnButton_mazzer   = point3D(*pointsList.loc[25, ['X','Y','Z']])
    mazzerOffButton_mazzer  = point3D(*pointsList.loc[24, ['X','Y','Z']])
    mazzerToolDistance      = pointsList.loc[50, 'Z']
    mazzerDoseHopperApex_w  = point3D(*pointsList.loc[2,  ['X','Y','Z']])
    mazzerDoseHopperEdge_w  = point3D(*pointsList.loc[3,  ['X','Y','Z']])
    mazzerBeanLidApex_w     = point3D(*pointsList.loc[4,  ['X','Y','Z']])

    # --- MZ_T_MZp: align Z from hopper apex->lid apex ---
    mz_ref_to_lid = mazzerBeanLidApex_w - mazzerDoseHopperApex_w
    bottom = np.sqrt(mz_ref_to_lid.x**2 + mz_ref_to_lid.y**2)
    top    = mz_ref_to_lid.z
    theta_prime = np.arctan2(top, bottom)

    MZ_T_MZp = Mat([
        [1, 0, 0,  0],
        [0, np.cos(theta_prime), -np.sin(theta_prime), 0],
        [0, np.sin(theta_prime),  np.cos(theta_prime), 0],
        [0, 0, 0, 1]
    ])

    # --- UR_T_MZp: in-plane heading from apex->edge, then locate at apex ---
    lid_vec = mazzerDoseHopperEdge_w - mazzerDoseHopperApex_w
    lid_len = np.sqrt(lid_vec.x**2 + lid_vec.y**2)
    cos_t   = lid_vec.y / lid_len
    sin_t   = -lid_vec.x / lid_len
    theta   = np.arctan2(sin_t, cos_t) - np.pi/2

    UR_T_MZp = Mat([
        [np.cos(theta), -np.sin(theta), 0, mazzerDoseHopperApex_w.x],
        [np.sin(theta),  np.cos(theta), 0, mazzerDoseHopperApex_w.y],
        [0, 0, 1, mazzerDoseHopperApex_w.z],
        [0, 0, 0, 1]
    ])

    # Full Mazzer frame 
    UR_T_MZ = UR_T_MZp * MZ_T_MZp

    MZ_T_PB_ON = Mat([
        [0, 0, -1, mazzerOnButton_mazzer.x],
        [0, 1,  0, mazzerOnButton_mazzer.y],
        [1, 0,  0, mazzerOnButton_mazzer.z],
        [0, 0,  0, 1]
    ])
    MZ_T_PB_OFF = Mat([
        [0, 0, -1, mazzerOffButton_mazzer.x],
        [0, 1,  0, mazzerOffButton_mazzer.y],
        [1, 0,  0, mazzerOffButton_mazzer.z],
        [0, 0,  0, 1]
    ])

    MT_T_PB = Mat([
        [1, 0, 0, 0],
        [0, 1, 0, 0],
        [0, 0, 1, float(mazzerToolDistance)],
        [0, 0, 0, 1]
    ])
    theta_cant = np.deg2rad(-50)
    TCP_T_MT = Mat([
        [np.cos(theta_cant), -np.sin(theta_cant), 0, 0],
        [np.sin(theta_cant),  np.cos(theta_cant), 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])

    dx, dy, dz = 0, 0, float(mazzerToolDistance)
    T_to_tip = Mat([[1,0,0, dx],[0,1,0, dy],[0,0,1, dz],[0,0,0,1]])
    T_from_tip = Mat([[1,0,0,-dx],[0,1,0,-dy],[0,0,1,-dz],[0,0,0,1]])

    Fixed_Rotation_X = RotX(np.deg2rad(-20))
    Fixed_Rotation_Y = RotY(np.deg2rad(-30))
    Fixed_Rotation_Z = RotZ(np.deg2rad(-20))
    Offset           = Trans(2, 8, 0)
    AvoidLeverOffset = Trans(0, 0, -20)
    TouchOnButton    = Trans(0, 0, 11)
    TouchOffButton   = Trans(-2, 0, 13)

    UR_T_TCP_ON = UR_T_MZ * MZ_T_PB_ON * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * AvoidLeverOffset
    UR5.MoveL(UR_T_TCP_ON, True)

    # move to on button
    UR_T_TCP_ON = UR_T_MZ * MZ_T_PB_ON * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset
    UR5.MoveL(UR_T_TCP_ON, True)

    # press ON
    UR_T_TCP_ON = UR_T_MZ * MZ_T_PB_ON * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset * TouchOnButton
    UR5.MoveL(UR_T_TCP_ON, True)
    sleep(1)

    # back to ON hover
    UR_T_TCP_ON = UR_T_MZ * MZ_T_PB_ON * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset
    UR5.MoveL(UR_T_TCP_ON, True)

    # move to OFF
    UR_T_TCP_OFF = UR_T_MZ * MZ_T_PB_OFF * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset
    UR5.MoveL(UR_T_TCP_OFF, True)

    # press OFF
    UR_T_TCP_OFF = UR_T_MZ * MZ_T_PB_OFF * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset * TouchOffButton
    UR5.MoveL(UR_T_TCP_OFF, True)
    sleep(1)

    # back to OFF hover
    UR_T_TCP_OFF = UR_T_MZ * MZ_T_PB_OFF * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset
    UR5.MoveL(UR_T_TCP_OFF, True)

def translate_in_target_frame(base_pose_robot, target_frame, dx=0, dy=0, dz=0):
    """
    Translate a robot pose by specified distances in a target coordinate frame.
    
    This function takes a pose in robot coordinates and applies a translation
    specified in another coordinate frame (e.g., Mazzer Scale, Cup Dispenser, etc.).
    The translation is properly transformed to account for the target frame's
    orientation relative to the robot frame.
    
    Args:
        base_pose_robot: Starting pose in robot world coordinates (Mat object)
        target_frame: Transformation matrix from target frame to robot frame (Mat object)
                     e.g., UR_T_MS for Mazzer Scale frame
        dx: Translation in target frame X direction (mm)
        dy: Translation in target frame Y direction (mm) 
        dz: Translation in target frame Z direction (mm)
    
    Returns:
        Mat: New pose in robot world coordinates after applying the translation
        
    Example:
        # Move 20mm up in Mazzer Scale Z direction
        new_pose = translate_in_target_frame(current_pose, UR_T_MS, dx=0, dy=0, dz=20)
        
        # Move 10mm right in Cup Dispenser X direction
        new_pose = translate_in_target_frame(current_pose, UR_T_CD, dx=10, dy=0, dz=0)
    """
    try:
        # Create pure translation matrix in target frame coordinates
        target_frame_translation = Trans(dx, dy, dz)
        
        # Transform the translation from target frame to robot world coordinates
        # Mathematical explanation:
        # 1. target_frame * target_frame_translation: Apply translation in target frame
        # 2. * target_frame.inv(): Transform back to get the equivalent robot movement
        # 3. Result: Pure translation matrix that moves in robot coordinates
        #    equivalent to moving dx,dy,dz in the target frame
        robot_frame_translation = target_frame * target_frame_translation * target_frame.inv()
        
        # Apply the transformed translation to the base pose
        return robot_frame_translation * base_pose_robot
        
    except Exception as e:
        print(f"Error in translate_in_target_frame: {e}")
        print(f"Inputs - dx:{dx}, dy:{dy}, dz:{dz}")
        raise


def taskB():
    """
    Executes Task B: Unlock the Mazzer Scale using the UR5 robot and Mazzer tool.
    This function computes the necessary transformations and moves the robot
    through a sequence to unlock the scale safely.
    """

    # Attach Mazzer tool to robot
    tls.mazzer_tool_attach_l_ati()
    time.sleep(1)

    # World-frame Mazzer Scale fasteners (define scale frame orientation)
    mazzerScaleFastenerLeft_world   = point(*pointsList.loc[6-1, ['X','Y','Z']])   # Fastener left (world) index 6
    mazzerScaleFastenerRight_world  = point(*pointsList.loc[7-1, ['X','Y','Z']])   # Fastener right (world) index 7

    # Local-frame Mazzer Scale unlock lever position (right = unlocked)
    mazzerScaleLockLeverRight_local = point(*pointsList.loc[31-1, ['X','Y','Z']])   # Unlock lever right (local) index 31

    # Tool geometry: tip distance along tool Z axis
    mazzerToolDistance = pointsList.loc[50, 'Z']  # tool tip distance (index 50)

    # === Compute orientation of Mazzer Scale frame ===
    # Calculate yaw angle from fastener positions
    vec = mazzerScaleFastenerRight_world - mazzerScaleFastenerLeft_world
    length = np.sqrt(vec.x**2 + vec.y**2)
    cos_theta = vec.y / length
    sin_theta = -vec.x / length
    theta = np.arctan2(sin_theta, cos_theta)

    # Combine rotations for lever orientation (adjust as needed for tool geometry)
    R = rotz(np.deg2rad(45)) * roty(np.deg2rad(45)) * rotx(np.deg2rad(180))

    # Transformation: World to Mazzer Scale frame (origin at left fastener)
    UR_T_MS = Mat([
        [np.cos(theta), -np.sin(theta), 0, mazzerScaleFastenerLeft_world.x],
        [np.sin(theta),  np.cos(theta), 0, mazzerScaleFastenerLeft_world.y],
        [0,              0,             1, mazzerScaleFastenerLeft_world.z],
        [0,              0,             0, 1]
    ])

    # Transformation: Mazzer Scale frame to unlock lever (local)
    MS_T_UNLOCK = Mat([
        [R[0,0], R[0,1], R[0,2], mazzerScaleLockLeverRight_local.x],
        [R[1,0], R[1,1], R[1,2], mazzerScaleLockLeverRight_local.y],
        [R[2,0], R[2,1], R[2,2], mazzerScaleLockLeverRight_local.z],
        [0,      0,      0,      1                       ]
    ])

    # Transformation: Tool tip offset along Z
    MT_T_PB = Mat([
        [1, 0, 0, 0                 ],
        [0, 1, 0, 0                 ],
        [0, 0, 1, mazzerToolDistance],
        [0, 0, 0, 1                 ]
    ])

    # Transformation: Tool mounting offset (rotation about Z)
    thetaTool = np.deg2rad(-50)
    TCP_T_MT = Mat([
        [np.cos(thetaTool), -np.sin(thetaTool), 0, 0],
        [np.sin(thetaTool),  np.cos(thetaTool), 0, 0],
        [0,                   0,                  1, 0],
        [0,                   0,                  0, 1]
    ])

    # Additional movement in scale frame coordinates (fine adjustment)
    dx = -80.0  
    dy = 117.5  
    dz = 0.0    
    MS_T_OFFSET = Trans(dx, dy, dz)

    # === Compute final unlock pose in world coordinates ===
    # Chain all transformations to get unlock target pose
    UR_T_UNLOCK = UR_T_MS * MS_T_OFFSET * MS_T_UNLOCK * MT_T_PB.inv() * TCP_T_MT.inv()

    # Approach pose: move above target in world Z for safety
    UR_T_APPROACH = UR_T_UNLOCK.copy()
    UR_T_APPROACH[2, 3] += 50  # Raise 20 mm in world Z

    # === Robot motion sequence ===
    # Move to approach position above unlock lever
    UR5.MoveL(UR_T_APPROACH, True)
    time.sleep(0.5)

    # Move down to unlock lever
    UR5.MoveL(UR_T_UNLOCK, True)
    time.sleep(0.5)

    # Slide lever to unlock position (in scale frame X direction)
    UR_T_SLIDE = translate_in_target_frame(UR_T_UNLOCK, UR_T_MS, dx=45, dy=0, dz=0)
    UR5.MoveL(UR_T_SLIDE, True)
    time.sleep(0.5)

    # Press down to ensure lever is fully unlocked
    UR_T_PRESS = translate_in_target_frame(UR_T_SLIDE, UR_T_MS, dx=0, dy=0, dz=-16)
    UR5.MoveL(UR_T_PRESS, True)
    time.sleep(0.5)

    # Retract tool up 
    UR_T_RETRACT = UR_T_PRESS.copy()
    UR_T_RETRACT[2, 3] += 50
    UR5.MoveL(UR_T_RETRACT, True)
    time.sleep(0.5)

taskB()
# taskC()
# taskM()

# if __name__ == "__main__":
    # Load calibration points from file and execute Task B
    # RDK, UR5, tls = init_task()
    # 
