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


#=========================== Small utilities =================================

class point3D:
    def __init__(self, x, y, z):
        self.x, self.y, self.z = float(x), float(y), float(z)
    def __add__(self, o): return point3D(self.x+o.x, self.y+o.y, self.z+o.z)
    def __sub__(self, o): return point3D(self.x-o.x, self.y-o.y, self.z-o.z)

def RotX(a):
    c, s = np.cos(a), np.sin(a)
    return Mat([[1,0,0,0],[0,c,-s,0],[0,s,c,0],[0,0,0,1]])

def RotY(a):
    c, s = np.cos(a), np.sin(a)
    return Mat([[c,0,s,0],[0,1,0,0],[-s,0,c,0],[0,0,0,1]])

def RotZ(a):
    c, s = np.cos(a), np.sin(a)
    return Mat([[c,-s,0,0],[s,c,0,0],[0,0,1,0],[0,0,0,1]])

def Trans(x, y, z):
    return Mat([[1,0,0,x],[0,1,0,y],[0,0,1,z],[0,0,0,1]])

def init_task():
    return RDK, UR5, tls

#=========================== RoboDK bootstrap ================================
RUNMODE = RUNMODE_SIMULATE
RDK = Robolink()
RDK.setRunMode(RUNMODE_SIMULATE)
UR5 = RDK.Item("UR5", ITEM_TYPE_ROBOT)
tls = tools.Tools(RDK)

#=========================== Wait =======================================
def wait(t):
    if RUNMODE == RUNMODE_SIMULATE:
        sleep(t)

#=========================== Data load =======================================

pointsList = pd.read_excel(r"points.xlsx", sheet_name="robot_1")

#filename = r"C:\Code\ENMT482"
#import points
#pointsList = pd.read_excel(fr"{filename}\enmt482_assignment_2\points.xlsx", sheet_name="robot_1")

#=========================== Data classes ====================================

@dataclass
class point:
    x: float
    y: float
    z: float
    def __add__(self, other: "point") -> "point": return point(self.x+other.x, self.y+other.y, self.z+other.z)
    def __sub__(self, other: "point") -> "point": return point(self.x-other.x, self.y-other.y, self.z-other.z)
    def __mul__(self, scalar: float) -> "point": return point(self.x*scalar, self.y*scalar, self.z*scalar)
    def __truediv__(self, scalar: float) -> "point": return point(self.x/scalar, self.y/scalar, self.z/scalar)

#==================== Cup Dispenser transforms ======================

cupDispFrame_world   = point(*pointsList.loc[1-1,  ['X','Y','Z']])
cupDispFastener_world= point(*pointsList.loc[2-1,  ['X','Y','Z']])
cupDispFastener_local= point(*pointsList.loc[17-1, ['X','Y','Z']])


cupDispShut_local    = point(*pointsList.loc[19-1, ['X','Y','Z']])
cupDispOpen_local    = point(*pointsList.loc[18-1, ['X','Y','Z']])

# World -> Cup Dispenser frame
UR_T_CD = Mat([
    [0, 0,-1, cupDispFrame_world.x],
    [0, 1, 0, cupDispFrame_world.y],
    [1, 0, 0, cupDispFrame_world.z],
    [0, 0, 0, 1]
])

# CD local positions
CD_T_FS   = Trans(cupDispFastener_local.x, cupDispFastener_local.y, cupDispFastener_local.z)
CD_T_SHUT = Trans(cupDispShut_local.x,     cupDispShut_local.y,     cupDispShut_local.z - 2)
CD_T_OPEN = Trans(cupDispOpen_local.x,     cupDispOpen_local.y,     cupDispOpen_local.z - 3)


#============================== Mazzer tool transforms ==============================

# TCP -> Mazzer tool tip (50° cant + tip distance)

mazzerToolDistance   = pointsList.loc[51-1, 'Z']

theta_tool = np.deg2rad(-50)
TCP_T_MTT = Mat([
    [np.cos(theta_tool), -np.sin(theta_tool), 0, 0],
    [np.sin(theta_tool),  np.cos(theta_tool), 0, 0],
    [0, 0, 1, float(mazzerToolDistance)],
    [0, 0, 0, 1]
])

# Cup open/close targets
UR_T_SHUT = UR_T_CD * CD_T_SHUT * TCP_T_MTT.inv()
UR_T_PICKUP = UR_T_CD * CD_T_SHUT * TCP_T_MTT.inv() 
UR_T_OPEN = UR_T_CD * CD_T_OPEN * TCP_T_MTT.inv()

Z_OFF = 100
UR_T_PICKUP_ZWORLD = Mat(UR_T_PICKUP)
UR_T_PICKUP_ZWORLD[2, 3] -= Z_OFF

#============================== Mazzer scale transforms ==============================
# Define Mazzer Scale frame from fasteners
ms_left_global  = point(*pointsList.loc[6-1,  ['X','Y','Z']])   # world
ms_right_global = point(*pointsList.loc[7-1,  ['X','Y','Z']])   # world
ms_lever_r_local  = point(*pointsList.loc[31-1, ['X','Y','Z']])   # local
ms_right_local   = point(*pointsList.loc[28-1, ['X','Y','Z']])   # local
ms_BB_local    = point(*pointsList.loc[29-1, ['X','Y','Z']])   # local  


v = ms_right_global - ms_left_global
L = np.hypot(v.x, v.y)
cos_t = v.x / L
sin_t = v.y / L
theta_MS_global = np.arctan2(sin_t, cos_t)
theta_MS_local = np.arctan2(ms_right_local.y, ms_right_local.x)
theta_MS = theta_MS_global - theta_MS_local
print(np.rad2deg(theta_MS))
UR_T_MS = Mat([
    [np.cos(theta_MS), -np.sin(theta_MS), 0, ms_left_global.x],
    [np.sin(theta_MS),  np.cos(theta_MS), 0, ms_left_global.y],
    [0,              0,             1, ms_left_global.z],
    [0,              0,             0, 1]
])

#============================== Rancilio scale transforms ==============================
# Define Rancilio Scale frame from fasteners
rs_left  = point(*pointsList.loc[12-1,  ['X','Y','Z']])   # world
rs_right = point(*pointsList.loc[13-1,  ['X','Y','Z']])   # world
rs_pan = point(*pointsList.loc[41-1,  ['X','Y','Z']])   # local
rs_right_local = point(*pointsList.loc[40-1, ['X','Y','Z']])   # local

v_rs = rs_right - rs_left
L_rs = np.hypot(v_rs.x, v_rs.y)
cos_t_rs = v_rs.x / L_rs
sin_t_rs = v_rs.y / L_rs
theta_rs_global = np.arctan2(sin_t_rs, cos_t_rs)
theta_rs_local = np.arctan2(rs_right_local.y, rs_right_local.x)
theta_rs = theta_rs_global - theta_rs_local
UR_T_RS = Mat([
    [np.cos(theta_rs), -np.sin(theta_rs), 0, rs_left.x],
    [np.sin(theta_rs),  np.cos(theta_rs), 0, rs_left.y],
    [0               , 0                , 1, rs_left.z],
    [0               , 0                , 0, 1        ]
])

#============================== Rancilio Frame Transforms

rf_right = point(*pointsList.loc[11-1, ['X','Y','Z']])
rf_left = point(*pointsList.loc[10-1, ['X', 'Y','Z']])
rf_right_local = point(*pointsList.loc[36-1, ['X','Y','Z']])

v_rf = rf_right - rf_left
L_rf = np.hypot(v_rf.x, v_rf.y)
cos_t_rf = v_rf.x / L_rf
sin_t_rf = v_rf.y / L_rf
theta_rf_global = np.arctan2(sin_t_rf, cos_t_rf)
theta_rf_local = np.arctan2(rf_right_local.y, rf_right_local.x)
theta_rf = theta_rf_global - theta_rf_local

UR_T_RF = Mat([
    [np.cos(theta_rf), -np.sin(theta_rf), 0, rf_left.x],
    [np.sin(theta_rf),  np.cos(theta_rf), 0, rf_left.y],
    [0               , 0                , 1, rf_left.z],
    [0               , 0                , 0, 1        ]
])


#============================== Rancilio tool ============================== 
# Define points
RT_Basket_Center = point(*pointsList.loc[55-1,  ['X','Y','Z']])   # local
RT_Ball_Bearing  = point(*pointsList.loc[54-1,  ['X','Y','Z']])   # local
RT_Basket_Center = point(*pointsList.loc[55-1,  ['X','Y','Z']])   # local

RT_Ball_Bearing  = point(*pointsList.loc[54-1,  ['X','Y','Z']])   # local

TCP_T_POINT = Mat([
    [np.cos(theta_tool) , -np.sin(theta_tool), 0, 0                       ],
    [np.sin(theta_tool) ,  np.cos(theta_tool), 0, 0                       ],
    [0                  , 0                  , 1, float(RT_Basket_Center.z)],
    [0                  , 0                  , 0, 1                       ]
])

TCP_T_RT = Mat([
    [np.cos(theta_tool) , -np.sin(theta_tool), 0, 0],
    [np.sin(theta_tool) ,  np.cos(theta_tool), 0, 0],
    [0                  , 0                  , 1, 0],
    [0                  , 0                  , 0, 1]
])

RT_T_BBT = Mat([
    [1, 0, 0, RT_Ball_Bearing.x],
    [0, 1, 0, RT_Ball_Bearing.y],
    [0, 0, 1, RT_Ball_Bearing.z],
    [0, 0, 0, 1                ]
])
####################################################################
#============================== Tasks ==============================
####################################################################
#-----------------Task A -----------------
# Pick up the Rancilio tool and place it on the Mazzer Scale pan.
def taskA():
    # Init & tool
    RDK.Item("Reset_Simulation_L", ITEM_TYPE_PROGRAM).RunCode()
    tls.rancilio_tool_attach_l_ati()
    wait(1)    

    MS_T_BBS = Mat([
                    [1 , 0, 0, ms_BB_local.x  ],
                    [0 , 1, 0, ms_BB_local.y  ],
                    [0 , 0, 1, ms_BB_local.z  ],
                    [0 , 0, 0, 1              ]  
    ])

    print(MS_T_BBS)

    #rotate tool refrence frame to Mazzer scale referance frame

    BBS_T_BBT = Mat([
                    [0, 0 , 1, 0],
                    [0, -1, 0, 0],
                    [1, 0 , 0, 0],
                    [0, 0 , 0, 1]  
    ])

    #offsets tool to correct position
    RT_T_RT = Mat([
                    [ 1,  0,  0,  -5],
                    [ 0,  1,  0,  -4],
                    [ 0,  0,  1,  -3],
                    [ 0,  0,  0,  1 ]  
    ])

    UR_T_TCP = UR_T_MS * MS_T_BBS * BBS_T_BBT * RT_T_BBT.inv() * RT_T_RT * TCP_T_RT.inv()

    UR5.MoveJ([93.92, -100.97, 123.30, -62.33, -19.99, -220], True);wait(0.5)

    UR5.MoveJ([110.92, -100.97, 147.30, -44.32, 62.01, -220], True);wait(0.5)

    UR5.MoveJ([151.658162, -85.922235, 139.339312, -53.417077, 121.671527, -220.], True); wait(0.5)
    
    UR5.MoveJ([140.987672, -76.359466, 127.178985, -50.819519, 111.001037, -220], True); wait(0.5)

    UR5.MoveL(UR_T_TCP, True); wait(0.5)
    
    MS_slide_back = translate_in_target_frame(UR_T_TCP, UR_T_MS, dx=-45, dy=0, dz=0)
    
    tls.student_tool_detach()
    RDK.Item("Show_Mazzer_Scale_Rancilio_Tool", ITEM_TYPE_PROGRAM).RunCode()
    tool = RDK.Item("Rancilio_Tool_(UR5)", ITEM_TYPE_TOOL)
    tool.setVisible(False, False)
    sleep(1) # wait for tool attach DO NOT CHANGE TO WAIT!!!!!!!!!!!
    

    UR5.MoveL(MS_slide_back, True); wait(0.5)
    
    MS_retreat = translate_in_target_frame(MS_slide_back, UR_T_MS, dx=0, dy=-40, dz=50)
    
    UR5.MoveL(MS_retreat, True); wait(0.5)
    
    

    

    # Frame building

#---------------- Task B -----------------

def translate_in_target_frame(base_pose_robot, target_frame, dx=0, dy=0, dz=0):
    target_frame_translation = Trans(dx, dy, dz)
    robot_frame_translation = target_frame * target_frame_translation * target_frame.inv()
    return robot_frame_translation * base_pose_robot

def taskB():
    """
    Executes Task B: Unlock the Mazzer Scale using the UR5 robot and Mazzer tool.
    Computes transforms from the spreadsheet and runs the unlock sequence.
    """
    tls.mazzer_tool_attach_l_ati()
    wait(1)

    
    MS_T_UNLOCK = Mat([
        [1, 0, 0, ms_lever_r_local.x],
        [0, 1, 0, ms_lever_r_local.y],
        [0, 0, 1, ms_lever_r_local.z],
        [0, 0, 0, 1        ]
    ])  
    
    R = rotz(np.deg2rad(0)) * roty(np.deg2rad(0)) * rotx(np.deg2rad(-135))
    
    UNLOCK_T_MTT = Mat([
        [R[0,0], R[0,1], R[0,2], 0],
        [R[1,0], R[1,1], R[1,2], 0],
        [R[2,0], R[2,1], R[2,2], 0],
        [0, 0, 0, 1        ]
    ])  
    
    MS_T_OFFSET = Trans(-80.0, 117.5, 0.0)

    UR_T_UNLOCK   = UR_T_MS * MS_T_UNLOCK * UNLOCK_T_MTT * TCP_T_MTT.inv()
    UR_T_APPROACH = Mat(UR_T_UNLOCK); UR_T_APPROACH[2,3] += 50

    UR_T_SLIDE = translate_in_target_frame(UR_T_UNLOCK, UR_T_MS, dx=-45, dy=0, dz=0)
    UR_T_PRESS = translate_in_target_frame(UR_T_SLIDE,  UR_T_MS, dx=0,  dy=0, dz=-20)
    UR_T_RETRACT = Mat(UR_T_PRESS); UR_T_RETRACT[2,3] += 50
    
    UR5.MoveJ([103.294451, -87.084113, 117.029404, -103.955260, -47.687938, -62.938557]); wait(0.5)

    UR5.MoveL(UR_T_UNLOCK,   True); wait(0.5)
    UR5.MoveL(UR_T_SLIDE,    True); wait(0.5)
    UR5.MoveL(UR_T_PRESS,    True); wait(0.5)
    UR5.MoveL(UR_T_RETRACT,  True); wait(0.5)
    
def taskC():
    # Init & tool
    tls.mazzer_tool_attach_l_ati()
    wait(1)

    # Points
    mazzerOnButton_mazzer   = point3D(*pointsList.loc[25, ['X','Y','Z']])
    mazzerOffButton_mazzer  = point3D(*pointsList.loc[24, ['X','Y','Z']])
    mazzerToolDistance      = pointsList.loc[50, 'Z']
    mazzerDoseHopperApex_w  = point3D(*pointsList.loc[2,  ['X','Y','Z']])
    mazzerDoseHopperEdge_w  = point3D(*pointsList.loc[3,  ['X','Y','Z']])
    mazzerBeanLidApex_w     = point3D(*pointsList.loc[4,  ['X','Y','Z']])

    # Frame building
    mz_ref_to_lid = mazzerBeanLidApex_w - mazzerDoseHopperApex_w
    bottom = np.hypot(mz_ref_to_lid.x, mz_ref_to_lid.y)
    theta_prime = np.arctan2(mz_ref_to_lid.z, bottom)

    MZ_T_MZp = Mat([
        [1, 0, 0, 0],
        [0, np.cos(theta_prime), -np.sin(theta_prime), 0],
        [0, np.sin(theta_prime),  np.cos(theta_prime), 0],
        [0, 0, 0, 1]
    ])

    lid_vec = mazzerDoseHopperEdge_w - mazzerDoseHopperApex_w
    lid_len = np.hypot(lid_vec.x, lid_vec.y)
    cos_t   = lid_vec.y / lid_len
    sin_t   = -lid_vec.x / lid_len
    theta   = np.arctan2(sin_t, cos_t) - np.pi/2

    UR_T_MZp = Mat([
        [np.cos(theta), -np.sin(theta), 0, mazzerDoseHopperApex_w.x],
        [np.sin(theta),  np.cos(theta), 0, mazzerDoseHopperApex_w.y],
        [0, 0, 1, mazzerDoseHopperApex_w.z],
        [0, 0, 0, 1]
    ])

    UR_T_MZ = UR_T_MZp * MZ_T_MZp

    MZ_T_PB_ON  = Mat([[0,0,-1, mazzerOnButton_mazzer.x],
                       [0,1,0, mazzerOnButton_mazzer.y],
                       [1,0,0, mazzerOnButton_mazzer.z],
                       [0,0,0,1]])
    
    MZ_T_PB_OFF = Mat([[0,0,-1, mazzerOffButton_mazzer.x],
                       [0,1,0, mazzerOffButton_mazzer.y],
                       [1,0,0, mazzerOffButton_mazzer.z],
                       [0,0,0,1]])

    MT_T_PB = Mat([[1,0,0,0],
                   [0,1,0,0],
                   [0,0,1,float(mazzerToolDistance)],
                   [0,0,0,1]])
    
    theta_cant = np.deg2rad(-50)
    TCP_T_MT = Mat([
        [np.cos(theta_cant), -np.sin(theta_cant), 0, 0],
        [np.sin(theta_cant),  np.cos(theta_cant), 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])

    dx, dy, dz = 0, 0, float(mazzerToolDistance)
    T_to_tip   = Trans(dx,dy,dz)
    T_from_tip = Trans(-dx,-dy,-dz)

    Fixed_Rotation_X = RotX(np.deg2rad(-20))
    Fixed_Rotation_Y = RotY(np.deg2rad(-30))
    Fixed_Rotation_Z = RotZ(np.deg2rad(-20))
    Offset_ON        = Trans(1, 8, 0)
    Offset_OFF       = Trans(0, 11, 0)
    AvoidLeverOffset = Trans(0, 0, -20)
    TouchOnButton    = Trans(0, 0, 11)
    TouchOffButton   = Trans(-2, 0, 9)

    UR_T_TCP_ON = UR_T_MZ * MZ_T_PB_ON  * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * AvoidLeverOffset
    UR5.MoveL(UR_T_TCP_ON, True)

    UR_T_TCP_ON = UR_T_MZ * MZ_T_PB_ON  * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset_ON
    UR5.MoveL(UR_T_TCP_ON, True)

    UR_T_TCP_ON = UR_T_MZ * MZ_T_PB_ON  * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset_ON * TouchOnButton
    UR5.MoveL(UR_T_TCP_ON, True); wait(1)

    UR_T_TCP_ON = UR_T_MZ * MZ_T_PB_ON  * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset_ON
    UR5.MoveL(UR_T_TCP_ON, True)

    UR_T_TCP_OFF = UR_T_MZ * MZ_T_PB_OFF * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset_OFF
    UR5.MoveL(UR_T_TCP_OFF, True)

    UR_T_TCP_OFF = UR_T_MZ * MZ_T_PB_OFF * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset_OFF * TouchOffButton
    UR5.MoveL(UR_T_TCP_OFF, True); wait(1)

    UR_T_TCP_OFF = UR_T_MZ * MZ_T_PB_OFF * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset_OFF
    UR5.MoveL(UR_T_TCP_OFF, True)
    
#---------------- Task E -----------------
    
def taskE():
    """
    Task E: Lock the Mazzer scale
    """
    tls.mazzer_tool_attach_l_ati()
    wait(1)


    R = rotz(np.deg2rad(45)) * roty(np.deg2rad(45)) * rotx(np.deg2rad(180))
    MS_T_UNLOCK = Mat([
        [R[0,0], R[0,1], R[0,2], ms_lever_r_local.x],
        [R[1,0], R[1,1], R[1,2], ms_lever_r_local.y],
        [R[2,0], R[2,1], R[2,2], ms_lever_r_local.z],
        [0,      0,      0,      1]
    ])

    MS_T_OFFSET = Trans(-40.0, 117.5, 0.0)

    UR_T_UNLOCK   = UR_T_MS * MS_T_OFFSET * MS_T_UNLOCK * TCP_T_MTT.inv()
    UR_T_APPROACH = Mat(UR_T_UNLOCK); UR_T_APPROACH[2,3] += 50

    SLIDE_BACK   = -45   
    PRESS_DEPTH  = -10   

    UR5.MoveL(UR_T_APPROACH, True)
    wait(0.4)
    UR5.MoveL(UR_T_UNLOCK,   True)
    wait(0.2)

    # slide back in MS +X/-X 
    UR_T_SLIDE_BACK = translate_in_target_frame(UR_T_UNLOCK, UR_T_MS, dx=SLIDE_BACK, dy=0, dz=0)
    UR5.MoveL(UR_T_SLIDE_BACK, True); wait(0.2)

    # shallow press to lock
    UR_T_PRESS_LOCK = translate_in_target_frame(UR_T_SLIDE_BACK, UR_T_MS, dx=0, dy=0, dz=PRESS_DEPTH)
    UR5.MoveL(UR_T_PRESS_LOCK, True); wait(0.2)

    # retract up
    UR_T_RETRACT = Mat(UR_T_PRESS_LOCK); UR_T_RETRACT[2,3] += 50
    UR5.MoveL(UR_T_RETRACT, True); wait(0.4)
    
#---------------- Task M -----------------

def taskM():
    # Reset & attach tool
    RDK.Item("Reset_Simulation_L", ITEM_TYPE_PROGRAM).RunCode()
    tls.mazzer_tool_attach_l_ati()
    wait(1)

    # Intermediates → Cup actions
    UR5.MoveJ([18.21, -104.08, 61.66, -63.57, -90.0, -207.99], True); wait(1)
    UR5.MoveJ([-1.4,  -122.08, 133.07,-193.30, -90.0, -207.99], True); wait(1)
    UR5.MoveJ([7.226492, -67.173169, 131.934509, -247.104791, -97.617426, -40.2], True); wait(1)

    UR5.MoveL(UR_T_SHUT, True); wait(1)
    UR5.MoveL(UR_T_OPEN, True)
    RDK.Item("Show_Cup_Dispenser_Open", ITEM_TYPE_PROGRAM).RunCode(); wait(1)

    UR5.MoveL(UR_T_SHUT, True)
    RDK.Item("Show_Cup_Dispenser_Shut", ITEM_TYPE_PROGRAM).RunCode(); wait(1)

    # Lift 50 mm in world Z
    UR_T_LIFT = Mat(UR_T_SHUT)
    UR_T_LIFT[2,3] += 50
    UR5.MoveL(UR_T_LIFT, True); wait(1)


#---------------- Task N -----------------
def taskN():

    cupDispFrame_world   = point(*pointsList.loc[1-1,  ['X','Y','Z']])
    cupDispCupRim_local = point(*pointsList.loc[20-1, ['X','Y','Z']])

    RDK.Item("Reset_Simulation_L", ITEM_TYPE_PROGRAM).RunCode()
    tls.cup_tool_attach_l_ati()
    wait(1)

    UR5.MoveJ([18.21, -104.08, 61.66, -63.57, -90.0, -207.99], True); wait(1)

    CD_T_CR = Mat([
        [1, 0, 0, cupDispCupRim_local.x],
        [0, 1, 0, cupDispCupRim_local.y],
        [0, 0, 1, cupDispCupRim_local.z],
        [0, 0, 0, 1]
    ])

    CR_T_CTO = Mat([
        [1, 0, 0, -25],
        [0, 1, 0, 0],   
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])

    cupTool_CenterOpen = point(*pointsList.loc[48-1, ['X','Y','Z']]) #local
    cupTool_CenterClose= point(*pointsList.loc[49-1, ['X','Y','Z']]) #local

    CT_T_CTO = Mat([ 
        [1, 0, 0, cupTool_CenterOpen.x],
        [0, 1, 0, cupTool_CenterOpen.y],   
        [0, 0, 1, cupTool_CenterOpen.z],
        [0, 0, 0, 1]
    ])

    theta_tool = np.deg2rad(-50)
    
    TCP_T_CT = Mat([
        [np.cos(theta_tool), -np.sin(theta_tool), 0, 0],
        [np.sin(theta_tool),  np.cos(theta_tool), 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])

    UR_T_PICK = UR_T_CD * CD_T_CR * CR_T_CTO * CT_T_CTO.inv() * TCP_T_CT.inv()

    UR5.MoveJ([18.200000, -104.070000, 105.060000, -63.570000, 79.840000, -207.980000], True); wait(1)
    UR5.MoveJ([18.226298, -110.846897, 151.663576, -40.816679, 108.226298, -220.000000], True); wait(1)
    tls.cup_tool_open_ur5()
    wait(1)
    UR5.MoveL(UR_T_PICK, True); wait(1)
    tls.cup_tool_shut_ur5()
    wait(1)
    UR5.MoveJ([10.686267, -85.670635, 126.223001, -40.552366, 100.686267, -220.000000], True); wait(1)
    UR5.MoveJ([18.226298, -110.846897, 151.663576, -40.816679, 108.226298, -220.000000], True); wait(1)

    RS_T_PAN = Mat([
        [1, 0, 0, rs_pan.x],
        [0, 1, 0, rs_pan.y],
        [0, 0, 1, rs_pan.z],
        [0, 0, 0, 1]
    ])

    PAN_T_CTS = Mat([
        [0, 0, 1, 0],
        [0, -1, 0, 0],   
        [1, 0, 0, 80],
        [0, 0, 0, 1]
    ])

    CT_T_CTS = Mat([ 
        [1, 0, 0, cupTool_CenterClose.x],
        [0, 1, 0, cupTool_CenterClose.y],   
        [0, 0, 1, cupTool_CenterClose.z],
        [0, 0, 0, 1]
    ])


    UR_T_PAN = UR_T_RS * RS_T_PAN * PAN_T_CTS * CT_T_CTS.inv() * TCP_T_CT.inv()
   # UR_T_PAN_ = UR_T_RS * RS_T_PAN * PAN_T_CTS * CT_T_CTS.inv() * TCP_T_CT.inv()

    UR5.MoveJ([-28.739516, -110.615692, 140.783652, -30.167960, 1.397668, -220.000000], True); wait(1)
    UR5.MoveJ(UR_T_PAN, True); wait(1)
    UR5.MoveJ([12.327092, -85.421901, 120.961133, -35.539231, 42.464276, -220.000000], True); wait(1)
    tls.cup_tool_open_ur5(); wait(1)
    UR5.MoveJ([-28.739516, -110.615692, 140.783652, -30.167960, 1.397668, -220.000000], True); wait(1)

    tls.cup_tool_detach_l_ati()

def taskO():
    RDK.Item("Reset_Simulation_L", ITEM_TYPE_PROGRAM).RunCode()
    tls.mazzer_tool_attach_l_ati()

    rs_frame_world   = point(*pointsList.loc[12-1,  ['X','Y','Z']])   # world
    rs_level_right_local = point(*pointsList.loc[42-1, ['X','Y','Z']])   # local
    

    RS_T_LOCK = Mat([
                    [1 , 0, 0, rs_level_right_local.x],
                    [0 , 1, 0, rs_level_right_local.y],
                    [0 , 0, 1, rs_level_right_local.z],
                    [0 , 0, 0, 1        ]
    ])

    R_x = rotx(np.deg2rad(30)) 
    R_y = roty(np.deg2rad(20)) 
    R_z = rotz(np.deg2rad(20))

    LOCK_T_MTT = Mat([
                    [1 , 0, 0, 0  ],
                    [0 , 0, -1, 0  ],
                    [0 , 1, 0, 0  ],
                    [0      , 0     , 0     , 1  ]
    ])


    UR_T_LOCK = UR_T_RS * RS_T_LOCK * Trans(15,0, 0) * R_x * R_y * R_z * LOCK_T_MTT * TCP_T_MTT.inv()
    UR_T_UNLOCK = UR_T_RS * RS_T_LOCK * Trans(-22, 0, 0) * R_x * R_y * R_z * LOCK_T_MTT * TCP_T_MTT.inv()
    UR_T_DOWN = UR_T_RS * RS_T_LOCK * Trans(-22, 0, -11) * R_x * R_y * R_z * LOCK_T_MTT * TCP_T_MTT.inv()

    UR5.MoveJ(UR_T_LOCK, True); wait(1)
    UR5.MoveJ(UR_T_UNLOCK, True); wait(1)
    UR5.MoveJ(UR_T_DOWN, True); wait(1)
    
def taskP():
    rs_switch_local = point(*pointsList.loc[37-1,  ['X','Y','Z']])

    RDK.Item("Reset_Simulation_L", ITEM_TYPE_PROGRAM).RunCode()
    tls.mazzer_tool_attach_l_ati()

    RS_T_SWITCH = Mat([
                    [1 , 0, 0, rs_switch_local.x],
                    [0 , 1, 0, rs_switch_local.y],
                    [0 , 0, 1, rs_switch_local.z],
                    [0 , 0, 0, 1        ]
    ])

    SWITCH_T_MTT = Mat([
                    [ 0,  0, -1, 0], 
                    [ 1,  0,  0, 0],
                    [ 0, -1,  0, 0],
                    [ 0,  0,  0, 1],
])

    

    UR_T_SWITCH = UR_T_RF * RS_T_SWITCH * SWITCH_T_MTT * TCP_T_MTT.inv()
    UR_T_SWITCH_PUSH = UR_T_RF * RS_T_SWITCH * Trans(-7, 0, 0) * SWITCH_T_MTT * TCP_T_MTT.inv()

    # Need to weight scales
    UR5.MoveJ(UR_T_SWITCH, True); wait(1)
    UR5.MoveJ(UR_T_SWITCH_PUSH, True); wait(1) #on
    UR5.MoveJ(UR_T_SWITCH, True); wait(1)
    UR5.MoveJ(UR_T_SWITCH_PUSH, True); wait(1) #off
    UR5.MoveJ(UR_T_SWITCH, True); wait(1)
 

    
#------------------------------- Run -----------------------------------------

#taskA()
#taskB()
#taskC()
#taskE()
#taskM() THIS IS IN OTHER FILE, I -> M -> J
#taskN()
#taskO()
taskP()