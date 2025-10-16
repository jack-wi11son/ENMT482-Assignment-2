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

#=========================== Modbus scale client ==============================

import sys, time
from collections import deque
from modbus_scale_client import modbus_scale_client

def define_scale(name:str) -> modbus_scale_client:
    if name == "rancilio":
        return modbus_scale_client.ModbusScaleClient(host="192.168.20.4")
    elif name == "mazzer":
        return modbus_scale_client.ModbusScaleClient(host="192.168.20.3")
    raise ValueError("Incorrect IP address given")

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
RUNMODE = RUNMODE_RUN_ROBOT
RDK = Robolink()
RDK.setRunMode(RUNMODE)
UR5 = RDK.Item("UR5", ITEM_TYPE_ROBOT)
tls = tools.Tools(RDK)

#=========================== Wait =======================================
def wait(t):
    if RUNMODE == RUNMODE_SIMULATE:
        sleep(t)

#=========================== Data load =======================================

pointsList = pd.read_excel(r"points.xlsx", sheet_name="robot_1")

filename = r"D:"
# filename = r"C:\Code\ENMT482"
# import points
# pointsList = pd.read_excel(fr"{filename}\enmt482_assignment_2\points.xlsx", sheet_name="robot_1")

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

#============================== Cup tool =================================== 
cupTool_CenterOpen = point(*pointsList.loc[48-1, ['X','Y','Z']]) #local
cupTool_CenterClose= point(*pointsList.loc[49-1, ['X','Y','Z']]) #local

CT_T_CTO = Mat([ 
    [1, 0, 0, cupTool_CenterOpen.x],
    [0, 1, 0, cupTool_CenterOpen.y],   
    [0, 0, 1, cupTool_CenterOpen.z],
    [0, 0, 0, 1]
])

CT_T_CTS = Mat([ 
    [1, 0, 0, cupTool_CenterClose.x],
    [0, 1, 0, cupTool_CenterClose.y],   
    [0, 0, 1, cupTool_CenterClose.z],
    [0, 0, 0, 1]
])

#============================== Mazzer tool transforms =================================

# TCP -> Mazzer tool tip (50° cant + tip distance)
mazzerToolDistance   = pointsList.loc[51-1, 'Z']

theta_tool = np.deg2rad(-50)
TCP_T_MTT = Mat([
    [np.cos(theta_tool), -np.sin(theta_tool), 0, 0],
    [np.sin(theta_tool),  np.cos(theta_tool), 0, 0],
    [0, 0, 1, float(mazzerToolDistance)],
    [0, 0, 0, 1]
])

#============================== Rancilio tool ==========================================
# Define points
RT_Basket_Depth = pointsList.loc[64-1,  'X']   # local
RT_Basket_deg = pointsList.loc[63-1,  'X'] * -1   # angle in degress
RT_Basket_rad = np.deg2rad(RT_Basket_deg)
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

#============================== Mazzer scale transforms ================================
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
# print(np.rad2deg(theta_MS))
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

#============================== Rancilio Frame Transforms ==============================
# Define Rancilio frame from ref point fastener (ROTATION AROUND Z)
rf_right = point(*pointsList.loc[11-1, ['X','Y','Z']])
rf_left = point(*pointsList.loc[10-1, ['X', 'Y','Z']])
rf_right_local = point(*pointsList.loc[36-1, ['X','Y','Z']])
rf_group_local = point(*pointsList.loc[38-1, ['X','Y','Z']])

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

#============================ WDT Frame transforms =====================================
# Define WDT frame from fasteners (ROTATION AROUND Z)
wdt_frame_global  = point(*pointsList.loc[14-1,  ['X','Y','Z']])   # world
wdt_hole_global = point(*pointsList.loc[15-1,  ['X','Y','Z']])   # world
wdt_hole_local  = point(*pointsList.loc[45-1, ['X','Y','Z']])   # local
wdt_rotor_local   = point(*pointsList.loc[46-1, ['X','Y','Z']])   # local

v = wdt_hole_global - wdt_frame_global
L = np.hypot(v.x, v.y)
cos_t = v.x / L
sin_t = v.y / L
theta_WDT_global = np.arctan2(sin_t, cos_t)
theta_WDT_local = np.arctan2(wdt_hole_local.y, wdt_hole_local.x)
theta_WDT = theta_WDT_global - theta_WDT_local
# print(np.rad2deg(theta_WDT))
UR_T_WDT = Mat([
    [np.cos(theta_WDT), -np.sin(theta_WDT), 0, wdt_frame_global.x],
    [np.sin(theta_WDT),  np.cos(theta_WDT), 0, wdt_frame_global.y],
    [0,              0,             1, wdt_frame_global.z],
    [0,              0,             0, 1]
])

#============================= Cup Dispenser transforms ================================
cupDispFrame_world   = point(*pointsList.loc[1-1,  ['X','Y','Z']])
cupDispFastener_world= point(*pointsList.loc[2-1,  ['X','Y','Z']])
cupDispFastener_local= point(*pointsList.loc[17-1, ['X','Y','Z']])

cupDispShut_local    = point(*pointsList.loc[19-1, ['X','Y','Z']])
cupDispOpen_local    = point(*pointsList.loc[18-1, ['X','Y','Z']])
cupDispCupRim_local = point(*pointsList.loc[20-1, ['X','Y','Z']])
# World -> Cup Dispenser frame
UR_T_CD = Mat([
    [0, 0,-1, cupDispFrame_world.x],
    [0, 1, 0, cupDispFrame_world.y],
    [1, 0, 0, cupDispFrame_world.z],
    [0, 0, 0, 1]
])

#============================ PUQ Frame transforms =====================================
# Define puq frame from fasteners (ROTATION AROUND Z)
puq_frame_global  = point(*pointsList.loc[8-1,  ['X','Y','Z']])   # world
puq_edge_global = point(*pointsList.loc[9-1,  ['X','Y','Z']])   # world
puq_edge_local  = point(*pointsList.loc[33-1, ['X','Y','Z']])   # local
puq_centre_local   = point(*pointsList.loc[34-1, ['X','Y','Z']])   # local

v = puq_edge_global - puq_frame_global
L = np.hypot(v.x, v.y)
cos_t = v.x / L
sin_t = v.y / L
theta_puq_global = np.arctan2(sin_t, cos_t)
theta_puq_local = np.arctan2(puq_edge_local.y, puq_edge_local.x)
theta_puq = theta_puq_global - theta_puq_local
# print(np.rad2deg(theta_puq))
UR_T_PUQ = Mat([
    [np.cos(theta_puq), -np.sin(theta_puq), 0, puq_frame_global.x],
    [np.sin(theta_puq),  np.cos(theta_puq), 0, puq_frame_global.y],
    [0,              0,             1, puq_frame_global.z],
    [0,              0,             0, 1]
])

#============================ PC Frame transforms =====================================
# Define pc frame from button (ROTATION AROUND X)
pc_frame_global  = point(*pointsList.loc[56-1,  ['X','Y','Z']])   # world
pc_edge_global = point(*pointsList.loc[57-1,  ['X','Y','Z']])   # world
pc_edge_local  = point(*pointsList.loc[59-1, ['X','Y','Z']])   # local
pc_silicone_local   = point(*pointsList.loc[60-1, ['X','Y','Z']])   # local
pc_bristle_local   = point(*pointsList.loc[61-1, ['X','Y','Z']])   # local

v = pc_edge_global - pc_frame_global
L = np.hypot(v.y, v.z)
cos_t = v.y / L
sin_t = v.z / L
theta_pc_global = np.arctan2(sin_t, cos_t)
theta_pc_local = np.arctan2(pc_edge_local.z, pc_edge_local.y)
theta_pc = theta_pc_global - theta_pc_local
# FOR ROTATION AROUND X BUT THE EXCEL POINTS ARE COOKED
UR_T_PC = Mat([
    [1,                 0,                 0, pc_frame_global.x],
    [0,  np.cos(theta_pc), -np.sin(theta_pc), pc_frame_global.y],
    [0,  np.sin(theta_pc),  np.cos(theta_pc), pc_frame_global.z],
    [0,              0,             0, 1]
])



# # CD local positions
# CD_T_FS   = Trans(cupDispFastener_local.x, cupDispFastener_local.y, cupDispFastener_local.z)
# CD_T_SHUT = Trans(cupDispShut_local.x,     cupDispShut_local.y,     cupDispShut_local.z - 2)
# CD_T_OPEN = Trans(cupDispOpen_local.x,     cupDispOpen_local.y,     cupDispOpen_local.z - 3)

# # Cup open/close targets
# UR_T_SHUT = UR_T_CD * CD_T_SHUT * TCP_T_MTT.inv()
# UR_T_PICKUP = UR_T_CD * CD_T_SHUT * TCP_T_MTT.inv() 
# UR_T_OPEN = UR_T_CD * CD_T_OPEN * TCP_T_MTT.inv()

# Z_OFF = 100
# UR_T_PICKUP_ZWORLD = Mat(UR_T_PICKUP)
# UR_T_PICKUP_ZWORLD[2, 3] -= Z_OFF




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

    #print(MS_T_BBS)

    #rotate tool refrence frame to Mazzer scale referance frame

    BBS_T_BBT = Mat([
                    [0, 0 , 1, 0],
                    [0, -1, 0, 0],
                    [1, 0 , 0, 0],
                    [0, 0 , 0, 1]  
    ])

    #offsets tool to correct position
    RT_T_RT = Mat([
                    [ 1,  0,  0,  -4],
                    [ 0,  1,  0,  -5],
                    [ 0,  0,  1,  -3],
                    [ 0,  0,  0,  1 ]  
    ])

    offset = Trans(-1.36, -1.4, 0.4)

    UR_T_TCP = offset * UR_T_MS * MS_T_BBS * BBS_T_BBT * RT_T_BBT.inv() * RT_T_RT * TCP_T_RT.inv()

    UR5.MoveJ([93.92, -100.97, 123.30, -62.33, -19.99, -220], True);wait(0.5)

    UR5.MoveJ([110.92, -100.97, 147.30, -44.32, 62.01, -220], True);wait(0.5)

    UR5.MoveJ([151.658162, -85.922235, 139.339312, -53.417077, 121.671527, -220.], True); wait(0.5)
    
    UR5.MoveJ([143.878483, -78.907492, 130.717917, -51.783167, 113.927419, -220.009369], True); wait(0.5)

    LIFT = offset * UR_T_MS * MS_T_BBS * BBS_T_BBT * RT_T_BBT.inv() * RT_T_RT * Trans(20,0,-0.5) * TCP_T_RT.inv()
    UR5.MoveL(LIFT, True)
    wait(1)

    UR5.MoveL(UR_T_TCP, True); wait(0.5)


    
    MS_slide_back = translate_in_target_frame(UR_T_TCP, UR_T_MS, dx=-45, dy=0, dz=0)
    
    tls.student_tool_detach()
    RDK.Item("Show_Mazzer_Scale_Rancilio_Tool", ITEM_TYPE_PROGRAM).RunCode()
    tool = RDK.Item("Rancilio_Tool_(UR5)", ITEM_TYPE_TOOL)
    tool.setVisible(False, False)
    sleep(1) # wait for tool attach DO NOT CHANGE TO WAIT!!!!!!!!!!!
    

    #UR5.MoveL(MS_slide_back, True); wait(0.5)
    APPROACH = offset * UR_T_MS * MS_T_BBS * BBS_T_BBT * RT_T_BBT.inv() * RT_T_RT * Trans(0,0,-30) * TCP_T_RT.inv()
    UR5.MoveL(APPROACH, True)
    wait(1)
    
    MS_retreat = translate_in_target_frame(MS_slide_back, UR_T_MS, dx=0, dy=-40, dz=50)
    
    UR5.MoveL(MS_retreat, True); wait(0.5)
    
    

    

    # Frame building


#---------------- Task B -----------------
#Use the Mazzer tool to unlock the Mazzer Scale.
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
        [1 , 0, 0, 0],
        [0 , 1, 0, 0],
        [0 , 0, 1, 0],
        [0 , 0, 0, 1]
    ])

    UR_T_UNLOCK   = UR_T_MS * MS_T_UNLOCK  * Trans(10, 0, 0) * UNLOCK_T_MTT * R * TCP_T_MTT.inv()
    UR_T_SLIDE    = UR_T_MS * MS_T_UNLOCK  * Trans(-25, 0, 0) * UNLOCK_T_MTT * R * TCP_T_MTT.inv()
    UR_T_DOWN     = UR_T_MS * MS_T_UNLOCK  * Trans(-25, 0, -13) * UNLOCK_T_MTT * R * TCP_T_MTT.inv()
    
    UR5.MoveJ([103.290000, -87.080000, 117.020000, -103.950000, -47.680000, -213.000000]); wait(0.5)

    UR5.MoveL(UR_T_UNLOCK,   True); wait(0.5)
    UR5.MoveL(UR_T_SLIDE,    True); wait(0.5)
    UR5.MoveL(UR_T_DOWN,    True); wait(0.5)
    
    #retreat safely
    UR5.MoveL(UR_T_SLIDE,    True); wait(0.5)
    UR5.MoveJ([98.888706, -79.607190, 125.844041, -116.407206, -49.065521, -68.678246]); wait(0.5)
    # UR5.MoveJ([103.294451, -87.084113, 117.029404, -103.955260, -47.687938, -62.938557]); wait(0.5)

#---------------- Task C -----------------
# Use the Mazzer tool to turn the Mazzer on, wait 15s, and turn the Mazzer off.
def taskC():
    UR5.MoveJ([101.810000, -59.490000, 110.140000, -162.130000, -25.930000, -57.000000]); wait(0.5)

    # Points
    mazzerOnButton_mazzer   = point3D(*pointsList.loc[26-1, ['X','Y','Z']])
    mazzerOffButton_mazzer  = point3D(*pointsList.loc[25-1, ['X','Y','Z']])
    mazzerToolDistance      = pointsList.loc[51-1, 'Z']
    mazzerDoseHopperApex_w  = point3D(*pointsList.loc[3-1,  ['X','Y','Z']])
    mazzerDoseHopperEdge_w  = point3D(*pointsList.loc[4-1,  ['X','Y','Z']])
    mazzerBeanLidApex_w     = point3D(*pointsList.loc[5-1,  ['X','Y','Z']])

    # Frame building
    mz_ref_to_lid = mazzerBeanLidApex_w - mazzerDoseHopperApex_w
    bottom = np.hypot(mz_ref_to_lid.x, mz_ref_to_lid.y)
    theta_prime = np.arctan2(mz_ref_to_lid.z, bottom)

    MZp_T_MZ = Mat([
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

    UR_T_MZ = UR_T_MZp * MZp_T_MZ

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
    # UR5.MoveL(UR_T_TCP_ON, True)

    UR_T_TCP_ON = UR_T_MZ * MZ_T_PB_ON  * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset_ON
    UR5.MoveL(UR_T_TCP_ON, True)

    UR_T_TCP_ON = UR_T_MZ * MZ_T_PB_ON  * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset_ON * TouchOnButton
    UR5.MoveL(UR_T_TCP_ON, True); wait(1)

    UR_T_TCP_ON = UR_T_MZ * MZ_T_PB_ON  * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset_ON
    UR5.MoveL(UR_T_TCP_ON, True)
    
    sleep(15) # Mazzer running time

    UR_T_TCP_OFF = UR_T_MZ * MZ_T_PB_OFF * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset_OFF
    UR5.MoveL(UR_T_TCP_OFF, True)

    UR_T_TCP_OFF = UR_T_MZ * MZ_T_PB_OFF * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset_OFF * TouchOffButton
    UR5.MoveL(UR_T_TCP_OFF, True); wait(1)

    UR_T_TCP_OFF = UR_T_MZ * MZ_T_PB_OFF * MT_T_PB.inv() * TCP_T_MT.inv() * (T_to_tip * Fixed_Rotation_X * Fixed_Rotation_Y * Fixed_Rotation_Z * T_from_tip) * Offset_OFF
    UR5.MoveL(UR_T_TCP_OFF, True)
    
    UR5.MoveJ([101.810000, -59.490000, 110.140000, -162.130000, -25.930000, -57.000000]); wait(0.5)
    
#---------------- Task E -----------------
# Use the Mazzer tool to pull the Mazzer dosing lever until the scale reports 20±0.1g of
# coffee grounds has been deposited in the Rancilio tool

def taskD():
    
    # Points
    mazzerDoseHopperApex_w  = point(*pointsList.loc[3-1,  ['X','Y','Z']]) #global
    mazzerDoseHopperEdge_w  = point(*pointsList.loc[4-1,  ['X','Y','Z']]) #global
    mazzerBeanLidApex_w     = point(*pointsList.loc[5-1,  ['X','Y','Z']]) #global
    mazzerDoseLevel_local   = point(*pointsList.loc[24-1, ['X','Y','Z']]) #local
    mazzerDoseBarEdge_local = point(*pointsList.loc[52-1, ['X','Y','Z']]) #local
    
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
        [0            , 0             , 1, mazzerDoseHopperApex_w.z],
        [0            , 0             , 0, 1                       ]
    ])

    UR_T_MZ = UR_T_MZp * MZ_T_MZp
    
    MZ_T_MZL = Mat([[1, 0, 0, mazzerDoseLevel_local.x],
                    [0, 1, 0, mazzerDoseLevel_local.y],
                    [0, 0, 1, mazzerDoseLevel_local.z],
                    [0, 0, 0, 1]
    ])
    
   
    
    TCP_T_MT = Mat([
    [np.cos(theta_tool) , -np.sin(theta_tool)   , 0, 0],
    [np.sin(theta_tool) ,  np.cos(theta_tool)   , 0, 0],
    [0                  , 0                     , 1, 0],
    [0                  , 0                     , 0, 1]
    ])
    
    TCP_T_MTL = TCP_T_MT * Trans(mazzerDoseBarEdge_local.x, mazzerDoseBarEdge_local.y, mazzerDoseBarEdge_local.z)
    
    R = rotz(np.deg2rad(0)) * roty(np.deg2rad(0)) * rotx(np.deg2rad(200))
    MZL_T_MTL    = Mat([
        [R[0,0], R[0,1], R[0,2], -10],
        [R[1,0], R[1,1], R[1,2], 0],
        [R[2,0], R[2,1], R[2,2], -20],
        [0     , 0     , 0     , 1]
    ]) 
    
     
    UR_T_MZL = UR_T_MZ * MZ_T_MZL * MZL_T_MTL * TCP_T_MTL.inv()

    UR5.MoveJ([86.311688, -89.014972, 124.883124, -113.932405, -24.575611, -93.717614], True); wait(0.5)
    UR5.MoveJ([112.150000, -73.052784, -253.164891+360, -29.532325, 86.180000, -130.290000], True); wait(0.5)
    
    scale = define_scale("mazzer")
    scale.tare()
    g = scale.read()
    
    UR5.MoveL(UR_T_MZL); wait(0.5)

    pushDistanceZ = -105  # distance to push Mazzer lever in mm
    maxY = -8      # max Y offset when pushing Mazzer lever
    pushed = False

    # # 85 corresponds to linear distance from 60 degree pull

    UR_T_Quater_Push = translate_in_target_frame(UR_T_MZL, UR_T_MZL* TCP_T_MT.inv(), dx=0, dy=maxY/2, dz=pushDistanceZ/4)
    UR_T_Half_Push = translate_in_target_frame(UR_T_MZL, UR_T_MZL* TCP_T_MT.inv(), dx=0, dy=maxY, dz=pushDistanceZ/2)
    UR_T_3Quater_Push =translate_in_target_frame(UR_T_MZL, UR_T_MZL* TCP_T_MT.inv(), dx=0, dy=0, dz=pushDistanceZ*3/4)
    UR_T_Push = translate_in_target_frame(UR_T_MZL, UR_T_MZL* TCP_T_MT.inv(), dx=0, dy=10, dz=pushDistanceZ)
   
    
    print(f"[INFO] Scale tared to {g:.1f} g")
    while True:
        g = scale.read()
        if g >= 19.9 and pushed == True:
            UR5.MoveL(UR_T_3Quater_Push, True); wait(0.5)
            UR5.MoveL(UR_T_Half_Push, True); wait(0.5)
            UR5.MoveL(UR_T_Quater_Push, True); wait(0.5)   
            UR5.MoveL(UR_T_MZL); wait(0.5)
            print(f"[INFO] Scale reached {g:.1f} g — Depressed")
            break
        elif g >= 19.9 and pushed == False:
            break
        elif g >= 10.0:
            UR5.MoveL(UR_T_Quater_Push, True); wait(0.5)  
            g = scale.read()
            print(f"[INFO] Scale reading {g:.1f} g")
            if g >= 19.9:
                UR5.MoveL(UR_T_MZL); wait(0.5) 
                break
            UR5.MoveL(UR_T_Half_Push, True); wait(0.5)
            g = scale.read()
            print(f"[INFO] Scale reading {g:.1f} g")
            if g >= 19.9:
                UR5.MoveL(UR_T_Quater_Push, True); wait(0.5)   
                UR5.MoveL(UR_T_MZL); wait(0.5)
                break
            UR5.MoveL(UR_T_3Quater_Push, True); wait(0.5)  
            g = scale.read()  
            print(f"[INFO] Scale reading {g:.1f} g")
            if g >= 19.9:
                UR5.MoveL(UR_T_Half_Push, True); wait(0.5)
                UR5.MoveL(UR_T_Quater_Push, True); wait(0.5)   
                UR5.MoveL(UR_T_MZL); wait(0.5)
                break
            UR5.MoveL(UR_T_Push, True); wait(0.5)  #on
            pushed = True
        else:
            UR5.MoveL(UR_T_Quater_Push, True); wait(0.5)  
            UR5.MoveL(UR_T_Half_Push, True); wait(0.5)      # OFF
            UR5.MoveL(UR_T_3Quater_Push, True); wait(0.5)     
            UR5.MoveL(UR_T_Push, True); wait(0.5)  #on
            pushed = True
        if g == -9999.9:
            print("[ERROR] Scale/broker not providing data"); break
        time.sleep(0.002)
        UR5.MoveL(UR_T_3Quater_Push, True); wait(0.5)
        UR5.MoveL(UR_T_Half_Push, True); wait(0.5)
        UR5.MoveL(UR_T_Quater_Push, True); wait(0.5)   
        UR5.MoveL(UR_T_MZL); wait(0.5); wait(0.5)
        pushed = False
        
        print(f"[INFO] Scale reading {g:.1f} g")
        
    UR5.MoveJ([115.589819, -71.362810, 105.289022, -29.684262, 86.625606, -130.250138], True); wait(0.5)
    UR5.MoveJ([110.994395, -90.344578, 121.299793, -26.679391, 82.042857, -130.592993], True); wait(0.5)
    UR5.MoveJ([88.730000, -88.960000, 119.490000, -59.370000, 27.150000, -101.960000], True); wait(0.5)
    
#---------------- Task E -----------------
# Use the Mazzer tool to lock the Mazzer Scale.
def taskE():
    """
    Task E: Lock the Mazzer scale
    """
    
    MS_T_UNLOCK = Mat([
        [1, 0, 0, ms_lever_r_local.x],
        [0, 1, 0, ms_lever_r_local.y],
        [0, 0, 1, ms_lever_r_local.z],
        [0, 0, 0, 1        ]
    ])  
    
    R = rotz(np.deg2rad(0)) * roty(np.deg2rad(0)) * rotx(np.deg2rad(-135))
    
    UNLOCK_T_MTT = Mat([
        [1 , 0, 0, 0],
        [0 , 1, 0, 0],
        [0 , 0, 1, 0],
        [0 , 0, 0, 1]
    ]) * R

    UR_T_UNLOCK   = UR_T_MS * MS_T_UNLOCK  * Trans(-15, 0, 0) * UNLOCK_T_MTT * TCP_T_MTT.inv()
    UR_T_SLIDE    = UR_T_MS * MS_T_UNLOCK  * Trans(15, 0, 0) * UNLOCK_T_MTT * TCP_T_MTT.inv()
    UR_T_DOWN     = UR_T_MS * MS_T_UNLOCK  * Trans(15, 0, -13) * UNLOCK_T_MTT * TCP_T_MTT.inv()
    
    UR5.MoveJ([103.294451, -87.084113, 117.029404, -103.955260, -47.687938, -62.938557]); wait(0.5)

    UR5.MoveL(UR_T_UNLOCK,   True); wait(0.5)
    UR5.MoveL(UR_T_SLIDE,    True); wait(0.5)
    UR5.MoveL(UR_T_DOWN,    True); wait(0.5)
    UR5.MoveL(UR_T_SLIDE,    True); wait(0.5)
    UR5.MoveJ([103.294451, -87.084113, 117.029404, -103.955260, -47.687938, -62.938557]); wait(0.5)
    UR5.MoveJ([118.331767, -100.128395, 108.063447, -99.094501, -90.285223, -206.941690]); wait(0.5)
    
    tls.mazzer_tool_detach_l_ati(); wait(0.5)

#-----------------Task F -----------------
# Remove the Rancilio tool from the Mazzer.
def taskF():

    UR5.MoveJ([93.92, -100.97, 123.30, -62.33, -19.99, -222.07], True)
    wait(1)
    
    UR5.MoveJ([110.92, -100.97, 147.30, -44.32, 62.01, -222.07], True)
    wait(1)

    UR5.MoveJ([143.438242, -76.834508, 133.042685, -56.312220, 113.333840, -220.257023], True) 
    wait(1)

    MS_T_BBS = Mat([
                    [1 , 0, 0, ms_BB_local.x  ],
                    [0 , 1, 0, ms_BB_local.y  ],
                    [0 , 0, 1, ms_BB_local.z  ],
                    [0 , 0, 0, 1              ]  
    ])

    #print(MS_T_BBS)

    #rotate tool refrence frame to Mazzer scale referance frame

    BBS_T_BBT = Mat([
                    [0, 0 , 1, 0],
                    [0, -1, 0, 0],
                    [1, 0 , 0, 0],
                    [0, 0 , 0, 1]  
    ])

    #offsets tool to correct position
    RT_T_RT = Mat([
                    [ 1,  0,  0,  -4],
                    [ 0,  1,  0,  -5],
                    [ 0,  0,  1,  -3],
                    [ 0,  0,  0,  1 ]  
    ])

    offset = Trans(-1.36, -1.4, 0.4)

    UR_T_TCP = offset * UR_T_MS * MS_T_BBS * BBS_T_BBT * RT_T_BBT.inv() * RT_T_RT * TCP_T_RT.inv()

    # Approach inline FIRST but back 30mm
    #APPROACH = UR_T_MS * MS_T_BBS * BBS_T_BBT * RT_T_BBT.inv() * RT_T_TC * Trans(0,0,-30) * TC_T_TCP
    APPROACH = offset * UR_T_MS * MS_T_BBS * BBS_T_BBT * RT_T_BBT.inv() * RT_T_RT * Trans(0,0,-30) * TCP_T_RT.inv()
    UR5.MoveL(APPROACH, True)
    wait(1)

    # Insert
    UR5.MoveL(UR_T_TCP, True)
    sleep(1)
    tls.student_tool_attach()
    sleep(1) # wait for tool attach DO NOT CHANGE TO WAIT!!!!!!!!!!!
    if RUNMODE == RUNMODE_SIMULATE:
        RDK.Item("Hide_Mazzer_Scale_Rancilio_Tool", ITEM_TYPE_PROGRAM).RunCode()
        RDK.Item("Rancilio_Tool_(UR5)", ITEM_TYPE_TOOL).setVisible(True, False)

    # Lift up
    #LIFT = UR_T_MS * MS_T_BBS * BBS_T_BBT * RT_T_BBT.inv() * RT_T_TC * Trans(20,0,-0.5) * TC_T_TCP
    LIFT = offset * UR_T_MS * MS_T_BBS * BBS_T_BBT * RT_T_BBT.inv() * RT_T_RT * Trans(20,0,-0.5) * TCP_T_RT.inv()
    UR5.MoveL(LIFT, True)
    wait(1)
    #RECEDE = UR_T_MS * MS_T_BBS * BBS_T_BBT * RT_T_BBT.inv() * RT_T_TC * Trans(20,0,-50) * TC_T_TCP
    RECEDE = offset * UR_T_MS * MS_T_BBS * BBS_T_BBT * RT_T_BBT.inv() * RT_T_RT * Trans(20,0,-50) * TCP_T_RT.inv()
    UR5.MoveL(RECEDE, True)
    wait(1)

#-----------------Task G -----------------
# Open the WDT fixture, and place the Rancilio tool into the WDT fixture.
def taskGH():

    tls.wdt_open()

    if RUNMODE == RUNMODE_SIMULATE:
        RDK.Item("Show_WDT_Open", ITEM_TYPE_PROGRAM).RunCode()

    UR5.MoveJ([120.778897, -96.897992, 150.099321, -52.938934, 40.622733, -220.353970], True)
    wait(1)

    UR5.MoveJ([124.427392, -99.756323, 146.581124, -46.472388, 34.310851, -220.433346], True)
    wait(1)
    
    # WDT frame to Rancilio basket center
    WDT_T_RCEN = Mat([
                        [ 0,  0,  -1,  0],
                        [ 0,  1,  0,  0],
                        [ 1,  0,  0,  RT_Basket_Depth],
                        [ 0,  0,  0,  1]   
    ])

    ANGLE_ADJUST = 0 #degree
    ANGLE_ADJUST = np.deg2rad(ANGLE_ADJUST)
    Basket_Flat_Angle = RT_Basket_rad + ANGLE_ADJUST

    RT_T_RCEN = Mat([
                    [ np.cos(Basket_Flat_Angle),  0,  np.sin(Basket_Flat_Angle),  RT_Basket_Center.x],
                    [ 0,  1,  0,                                          RT_Basket_Center.y],
                    [ -np.sin(Basket_Flat_Angle),  0,  np.cos(Basket_Flat_Angle), RT_Basket_Center.z],
                    [ 0,  0,  0,  1]   
    ])

    # accounts for tool 50 degree offset
    theta = np.deg2rad(50)
    RT_T_TCP = Mat([
                    [np.cos(theta), -np.sin(theta), 0, 0],
                    [np.sin(theta),  np.cos(theta), 0, 0],
                    [0, 0, 1, 0],
                    [0, 0, 0, 1]
    ])

    APPROACH = UR_T_WDT * Trans(0,0,35) * WDT_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveL(APPROACH, True)
    wait(1)

    UR_T_TCP = UR_T_WDT * WDT_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveL(UR_T_TCP, True)
    tls.student_tool_detach()
    sleep(1) # wait for tool attach DO NOT CHANGE TO WAIT!!!!!!!!!!!
    if RUNMODE == RUNMODE_SIMULATE:
        RDK.Item("Show_WDT_Rancilio_Tool", ITEM_TYPE_PROGRAM).RunCode()
        RDK.Item("Rancilio_Tool_(UR5)", ITEM_TYPE_TOOL).setVisible(False, False)

    RECEDE = UR_T_WDT * WDT_T_RCEN * RT_T_RCEN.inv() * Trans(0,0,-30) * RT_T_TCP
    UR5.MoveL(RECEDE, True)
    wait(1)

    tls.wdt_shut()
    if RUNMODE == RUNMODE_SIMULATE:
        robot_program = RDK.Item("Show_WDT_Shut", ITEM_TYPE_PROGRAM)
        robot_program.RunCode()

#-----------------Task I -----------------
# Use the Mazzer tool to turn the WDT rotor five full revolutions.
def taskI():

    UR5.MoveJ([117.86, -87.43, 139.97, -65.89, 48.71, -217.29], True)
    wait(1)

    tls.mazzer_tool_attach_l_ati()
    wait(1)

    UR5.MoveJ([157.715668, -72.035275, 42.199973, -60.167045, -89.983676, -120.00], True)
    wait(1)

    UR5.MoveJ([158.528734, -79.339260, 88.446552, -99.106803, -90.305739, -120.00], True)
    wait(1)

    # WDT frame to the rotor plate point
    WDT_T_ROTOR = Mat([
                        [ 1,  0,  0,  wdt_rotor_local.x],
                        [ 0,  1,  0,  wdt_rotor_local.y],
                        [ 0,  0,  1,  wdt_rotor_local.z],
                        [ 0,  0,  0,  1]   
    ])

    # Rotor plate point to Mazzer tool tip
    ROTOR_T_MTT = Mat([
                        [ -1,  0,  0,  0],
                        [ 0,  1,  0,  0],
                        [ 0,  0,  -1,  1],
                        [ 0,  0,  0,  1]   
    ])

    UR_T_TCP = UR_T_WDT * WDT_T_ROTOR * ROTOR_T_MTT * TCP_T_MTT.inv()
    UR5.MoveL(UR_T_TCP, True)
    wait(1)

    CIRC_RADIUS = 28
    for i in range(5):
        # # Half circle mode
        # circ_mid = Trans(CIRC_RADIUS,CIRC_RADIUS,0) * UR_T_TCP
        # circ_end = Trans(CIRC_RADIUS*2,0,0) * UR_T_TCP
        # UR5.MoveC(circ_mid, circ_end, True)
        # # Second half circle
        # circ_mid = Trans(CIRC_RADIUS,-CIRC_RADIUS,0) * UR_T_TCP
        # circ_end = UR_T_TCP
        # UR5.MoveC(circ_mid, circ_end, True)

        # Full Circle mode
        circ_mid = Trans(CIRC_RADIUS*2,0,0) * UR_T_TCP
        circ_end = Trans(0.1,-0.8,0) * UR_T_TCP
        UR5.MoveC(circ_mid, circ_end, True)
        UR5.MoveL(UR_T_TCP, True)

    wait(1)
    end_reset = Trans(3,10,0) * UR_T_TCP
    UR5.MoveL(end_reset, True)
    wait(1)
    UR5.MoveJ([157.80, -78.49, 88.38, -99.89, -90.19, -60.00], True)
    wait(1)

#-----------------Task M -----------------
# Use the Mazzer tool to operate the cup dispenser.
def taskM():
    
    # Intermediates → Cup actions
    UR5.MoveJ([138.000000, -88.270000, 142.410000, -230.190000, -96.950000, -40.430000], True)
    wait(1)
    UR5.MoveJ([15.000000, -88.270000, 153.000000, -230.190000, -96.950000, -40.430000], True)
    wait(1)
    
    # UR5.MoveJ([-1.4,  -122.08, 133.07,-193.30, -90.0, -207.99], True)
    # sleep(1)
    UR5.MoveJ([7.226492, -67.173169, 131.934509, -247.104791, -97.617426, -40.2], True)
    wait(1)

    # Cup Dispenser frame to the shut
    CD_T_SHUT = Mat([
                    [ 1,  0,  0,  cupDispShut_local.x],
                    [ 0,  1,  0,  cupDispShut_local.y],
                    [ 0,  0,  1,  cupDispShut_local.z],
                    [ 0,  0,  0,  1]   
    ])

    CD_T_OPEN = Mat([
                    [ 1,  0,  0,  cupDispOpen_local.x],
                    [ 0,  1,  0,  cupDispOpen_local.y],
                    [ 0,  0,  1,  cupDispOpen_local.z],
                    [ 0,  0,  0,  1]   
    ])

    # Cup open/close targets to mazzer tool, mazzer tool and CD frame are the same orientation
    UR_T_SHUT = UR_T_CD * CD_T_SHUT * Trans(0,0,-2) * TCP_T_MTT.inv()
    UR_T_OPEN = UR_T_CD * CD_T_OPEN * Trans(0,0,-3) * TCP_T_MTT.inv()
    UR_T_SHUT_FIRM = UR_T_CD * CD_T_SHUT * Trans(0,0,0.5) * TCP_T_MTT.inv()

    UR5.MoveL(UR_T_SHUT, True)
    wait(1)

    UR5.MoveL(UR_T_OPEN, True)
    if RUNMODE == RUNMODE_SIMULATE:
        RDK.Item("Show_Cup_Dispenser_Open", ITEM_TYPE_PROGRAM).RunCode()
    wait(1)

    UR5.MoveL(UR_T_SHUT_FIRM, True)
    sleep(1) # leave as sleep not wait
    UR5.MoveL(UR_T_SHUT, True)
    if RUNMODE == RUNMODE_SIMULATE:
        RDK.Item("Show_Cup_Dispenser_Shut", ITEM_TYPE_PROGRAM).RunCode()
        RDK.Item("Show_Cup_Dispenser_Cup", ITEM_TYPE_PROGRAM).RunCode()
        
    wait(1)

    # Lift 50 mm in world Z
    UR_T_LIFT = Mat(UR_T_SHUT)
    UR_T_LIFT[2,3] += 50
    UR5.MoveL(UR_T_LIFT, True)
    wait(1)
    
    UR5.MoveJ([8.655356, -77.598686, 139.805981, -242.268693, -98.487011, -40.425694], True)
    wait(1)
    UR5.MoveJ([16.590000, -103.920000, 126.690000, -109.770000, -96.950000, -40.430000], True)
    wait(1)
    UR5.MoveJ([102.590000, -103.920000, 126.690000, -109.770000, -96.950000, -40.430000], True)
    wait(1)
    tls.mazzer_tool_detach_l_ati()

#---------------- Task N -----------------
# Use the cup tool to pick up the dispensed cup, and place it on the Rancilio Scale pan.
def taskN():

    # RDK.Item("Reset_Simulation_L", ITEM_TYPE_PROGRAM).RunCode()
    # tls.cup_tool_attach_l_ati()
    # wait(1)

    # UR5.MoveJ([18.21, -104.08, 61.66, -63.57, -90.0, -207.99], True); wait(1)

    CD_T_CR = Mat([
        [1, 0, 0, cupDispCupRim_local.x],
        [0, 1, 0, cupDispCupRim_local.y],
        [0, 0, 1, cupDispCupRim_local.z],
        [0, 0, 0, 1]
    ])

    CR_T_CTO = Mat([
        [1, 0, 0, -22],
        [0, 1, 0, 0],   
        [0, 0, 1, 0],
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
    LIFT = UR_T_CD * CD_T_CR * CR_T_CTO * CT_T_CTO.inv() * Trans(20,0,0) * TCP_T_CT.inv()
    BACK = UR_T_CD * CD_T_CR * CR_T_CTO * CT_T_CTO.inv() * Trans(20,0,-100) * TCP_T_CT.inv()

    UR5.MoveJ([18.200000, -104.070000, 105.060000, -63.570000, 79.840000, -207.980000], True); wait(1)
    UR5.MoveJ([18.226298, -110.846897, 151.663576, -40.816679, 108.226298, -220.000000], True); wait(1)
    tls.cup_tool_open_ur5()
    wait(1)
    UR5.MoveL(UR_T_PICK, True)
    wait(1)
    tls.cup_tool_shut_ur5()
    if RUNMODE == RUNMODE_SIMULATE:
        RDK.Item("Hide_Cup_Dispenser_Cup", ITEM_TYPE_PROGRAM).RunCode()
        RDK.Item("Show_Cup_Tool_Cup", ITEM_TYPE_PROGRAM).RunCode()
    wait(1)
    UR5.MoveL(LIFT, True)
    wait(1)
    UR5.MoveL(BACK, True)
    wait(1)
    #UR5.MoveJ([10.686267, -85.670635, 126.223001, -40.552366, 100.686267, -220.000000], True); wait(1)
    #UR5.MoveJ([18.226298, -110.846897, 151.663576, -40.816679, 108.226298, -220.000000], True); wait(1)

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

    PAN_T_CTS_LEAVE = Mat([
        [0, 0, 1, -150],
        [0, -1, 0, 0],   
        [1, 0, 0, 80],
        [0, 0, 0, 1]
    ])


    UR_T_PAN = UR_T_RS * RS_T_PAN * PAN_T_CTS * CT_T_CTS.inv() * TCP_T_CT.inv()
    UR_T_PAN_LEAVE = UR_T_RS * RS_T_PAN * PAN_T_CTS_LEAVE * CT_T_CTS.inv() * TCP_T_CT.inv()

    UR5.MoveJ([-28.739516, -110.615692, 140.783652, -30.167960, 1.397668, -220.000000], True); wait(1)
    UR5.MoveJ([1.550232, -95.816649, 128.459643, -32.738732, 31.715523, -220.044007], True); wait(1)
    UR5.MoveL(UR_T_PAN, True); wait(1)
    #UR5.MoveL([12.327092, -85.421901, 120.961133, -35.539231, 42.464276, -220.000000], True); wait(1)
    tls.cup_tool_open_ur5()
    if RUNMODE == RUNMODE_SIMULATE:
        RDK.Item("Hide_Cup_Tool_Cup", ITEM_TYPE_PROGRAM).RunCode()
        RDK.Item("Show_Rancilio_Scale_Cup", ITEM_TYPE_PROGRAM).RunCode()
    wait(1)
    UR5.MoveL(UR_T_PAN_LEAVE, True); wait(1)
    #UR5.MoveL([-28.739516, -110.615692, 140.783652, -30.167960, 1.397668, -220.000000], True); wait(1)
    tls.cup_tool_shut_ur5(); wait(1)
    tls.cup_tool_detach_l_ati()

#-----------------Task J -----------------
# Open the WDT fixture, remove the Rancilio tool and close the WDT fixture.
def taskJ():

    UR5.MoveJ([-29.820000, -81.770000, -71.110000, -117.100000, 90.000000, -222.820000], True)
    wait(1)
    UR5.MoveJ([2.038497, -88.057391, -145.377989, -124.335362, -88.176404, -222.820000], True)
    wait(1)

    tls.wdt_open()

    if RUNMODE == RUNMODE_SIMULATE:
        RDK.Item("Show_WDT_Open", ITEM_TYPE_PROGRAM).RunCode()
    
    # WDT frame to Rancilio basket center
    WDT_T_RCEN = Mat([
                        [ 0,  0,  -1,  0],
                        [ 0,  1,  0,  0],
                        [ 1,  0,  0,  RT_Basket_Depth],
                        [ 0,  0,  0,  1]   
    ])

    ANGLE_ADJUST = 0 #degree
    ANGLE_ADJUST = np.deg2rad(ANGLE_ADJUST)
    Basket_Flat_Angle = RT_Basket_rad + ANGLE_ADJUST

    RT_T_RCEN = Mat([
                    [ np.cos(Basket_Flat_Angle),  0,  np.sin(Basket_Flat_Angle),  RT_Basket_Center.x],
                    [ 0,  1,  0,                                          RT_Basket_Center.y],
                    [ -np.sin(Basket_Flat_Angle),  0,  np.cos(Basket_Flat_Angle), RT_Basket_Center.z],
                    [ 0,  0,  0,  1]   
    ])

    # accounts for tool 50 degree offset
    theta = np.deg2rad(50)
    RT_T_TCP = Mat([
                    [np.cos(theta), -np.sin(theta), 0, 0],
                    [np.sin(theta),  np.cos(theta), 0, 0],
                    [0, 0, 1, 0],
                    [0, 0, 0, 1]
    ])

    APPROACH = UR_T_WDT * WDT_T_RCEN * RT_T_RCEN.inv() * Trans(0,0,-30) * RT_T_TCP
    UR5.MoveL(APPROACH, True)
    wait(1)

    UR_T_TCP = UR_T_WDT * WDT_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveL(UR_T_TCP, True)
    tls.student_tool_attach()
    if RUNMODE == RUNMODE_SIMULATE:
        RDK.Item("Hide_WDT_Rancilio_Tool", ITEM_TYPE_PROGRAM).RunCode()
        RDK.Item("Rancilio_Tool_(UR5)", ITEM_TYPE_TOOL).setVisible(True, False)
    sleep(1) # wait for tool attach DO NOT CHANGE TO WAIT!!!!!!!!!!!

    # Lift up
    LIFT = UR_T_WDT * Trans(0,0,50) * WDT_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveL(LIFT, True)
    wait(1)

    RECEDE = UR_T_WDT * Trans(130,0,35) * WDT_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveL(RECEDE, True)
    wait(1)

    tls.wdt_shut()
    if RUNMODE == RUNMODE_SIMULATE:
        robot_program = RDK.Item("Show_WDT_Shut", ITEM_TYPE_PROGRAM)
        robot_program.RunCode()

#-----------------Task K -----------------
# Place the Rancilio tool into the PUQ fixture, and wait 2 seconds while the machine tamps the coffee grounds.
def taskK():

    UR5.MoveJ([-25.229786, -80.035542, -155.476605, -118.757250, -155.170750, -214.794983], True)

    PUQ_T_PUQCEN = Mat([
                        [ 1,  0,  0,  puq_centre_local.x],
                        [ 0,  1,  0,  puq_centre_local.y],
                        [ 0,  0,  1,  puq_centre_local.z],
                        [ 0,  0,  0,  1]   
    ])

    PUQCEN_T_RCEN = Mat([
                        [ 0,  0,  -1,  0],
                        [ 0,  1,  0,  -1],
                        [ 1,  0,  0,  1],
                        [ 0,  0,  0,  1]   
    ])

    ANGLE_ADJUST = 0 #degree
    ANGLE_ADJUST = np.deg2rad(ANGLE_ADJUST)
    Basket_Flat_Angle = RT_Basket_rad + ANGLE_ADJUST

    # Rancilio Tool base to the basket centre with the basket angle applied
    RT_T_RCEN = Mat([
                    [ np.cos(Basket_Flat_Angle),  0,  np.sin(Basket_Flat_Angle),  RT_Basket_Center.x],
                    [ 0,  1,  0,                                          RT_Basket_Center.y],
                    [ -np.sin(Basket_Flat_Angle),  0,  np.cos(Basket_Flat_Angle), RT_Basket_Center.z],
                    [ 0,  0,  0,  1]   
    ])

    # accounts for tool 50 degree offset
    theta = np.deg2rad(50)
    RT_T_TCP = Mat([
                    [np.cos(theta), -np.sin(theta), 0, 0],
                    [np.sin(theta),  np.cos(theta), 0, 0],
                    [0, 0, 1, 0],
                    [0, 0, 0, 1]
    ])

    APPROACH = UR_T_PUQ * PUQ_T_PUQCEN * Trans(100,0,0) * PUQCEN_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveL(APPROACH, True)
    wait(1)

    INSERT = UR_T_PUQ * PUQ_T_PUQCEN * PUQCEN_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveL(INSERT, True)
    sleep(4)  # wait for tamping DO NOT CHANGE TO WAIT!!!!!!!!!!!

    RECEDE = APPROACH
    UR5.MoveL(RECEDE, True)
    wait(1)

#-----------------Task L -----------------
# Remove the Rancilio tool from the PUQ fixture, and insert it into the Rancilio group head.
def taskLS(task):

    RF_T_GROUP = Mat([
                    [ 1,  0,  0,  rf_group_local.x],
                    [ 0,  1,  0,  rf_group_local.y],
                    [ 0,  0,  1,  rf_group_local.z],
                    [ 0,  0,  0,  1]   
    ])

    GROUP_T_RCEN = Mat([
                    [ 0,  0,  -1,  0],
                    [ 0,  1,  0,  0],
                    [ 1,  0,  0,  0],
                    [ 0,  0,  0,  1]   
    ])

    ANGLE_ADJUST = -1 #degree
    ANGLE_ADJUST = np.deg2rad(ANGLE_ADJUST)
    Basket_Flat_Angle = RT_Basket_rad + ANGLE_ADJUST

    # Rancilio Tool base to the basket centre with the basket angle applied
    RT_T_RCEN = Mat([
                    [ np.cos(Basket_Flat_Angle),  0,  np.sin(Basket_Flat_Angle),  RT_Basket_Center.x],
                    [ 0,  1,  0,                                          RT_Basket_Center.y],
                    [ -np.sin(Basket_Flat_Angle),  0,  np.cos(Basket_Flat_Angle), RT_Basket_Center.z],
                    [ 0,  0,  0,  1]   
    ])

    # accounts for tool 50 degree offset
    theta = np.deg2rad(50)
    RT_T_TCP = Mat([
                    [np.cos(theta), -np.sin(theta), 0, 0],
                    [np.sin(theta),  np.cos(theta), 0, 0],
                    [0, 0, 1, 0],
                    [0, 0, 0, 1]
    ])

    # ADJUST IN COFFEE MACHINE FRAME, z is up, x is towards robot, y is to the right
    dx = -1 # -3 = 3mm toward coffee machine
    dy = -2.4 # -2 = 2mm to the left
    dz = 1
    START_ANGLE = -44
    ROTATE_ANGLE = 30
    END_ANGLE = -45 + ROTATE_ANGLE # -15 degrees is the end angle  
    APPROACH = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE)) * Trans(100,0,-20) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP

    MOVE_IN = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE)) * Trans(dx,dy,dz-20) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP

    MOVE_UP = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE)) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
                                                            #THIS ^^^ TRANS in coffee machine frame, z is up, x is towards robot, y is to the right

                                                              # This trans also would need changed
    #ROTATE_HALF = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad((-45+END_ANGLE)/2)) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    #ROTATE_IN = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(END_ANGLE)) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
                                                                # AND THIS ^^^ ONE TOO

    # CHANGE TO 20 LINEAR MOVES INSTEAD OF 1 MOVEC, TA said to do so
    ANGLE_INCREMENT = (END_ANGLE - START_ANGLE) / 20 # ~1.45 degrees per step
    ROTATE_P1 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (1 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P2 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (2 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P3 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (3 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P4 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (4 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P5 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (5 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    
    ROTATE_P6 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (6 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P7 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (7 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P8 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (8 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P9 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (9 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P10 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (10 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    
    ROTATE_P11 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (11 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P12 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (12 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P13 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (13 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P14 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (14 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P15 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (15 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    
    ROTATE_P16 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (16 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P17 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (17 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P18 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (18 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P19 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(START_ANGLE + (19 * ANGLE_INCREMENT))) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_P20 = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(END_ANGLE)) * Trans(dx,dy,dz) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
                                            
    RECEDE = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(END_ANGLE)) * Trans(50,0,0) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP

    if task == 'L':
        # UR5.MoveJ([-38.202940, -83.582134, -152.003279, -121.361578, -128.163400, -218.112422], True)
        # wait(1)
        UR5.MoveJ([-140.410000, -79.470000, -154.950000, -122.980000, -111.350000, -219.060000], True)
        wait(1)
        UR5.MoveJ([-101.427954, -85.311136, -147.190228, -113.660092, -50.987148, -233.233272], True)
        wait(2)
        
        UR5.MoveL(APPROACH, True)
        sleep(2)

        
        UR5.MoveL(MOVE_IN, True)
        sleep(2)

        
        UR5.MoveL(MOVE_UP, True)
        sleep(2)

        UR5.MoveL(ROTATE_P1, True)
        UR5.MoveL(ROTATE_P2, True)
        UR5.MoveL(ROTATE_P3, True)
        UR5.MoveL(ROTATE_P4, True)
        UR5.MoveL(ROTATE_P5, True)
        UR5.MoveL(ROTATE_P6, True)
        UR5.MoveL(ROTATE_P7, True)
        UR5.MoveL(ROTATE_P8, True)
        UR5.MoveL(ROTATE_P9, True)
        UR5.MoveL(ROTATE_P10, True)
        UR5.MoveL(ROTATE_P11, True)
        UR5.MoveL(ROTATE_P12, True)
        UR5.MoveL(ROTATE_P13, True)
        UR5.MoveL(ROTATE_P14, True)
        UR5.MoveL(ROTATE_P15, True)
        UR5.MoveL(ROTATE_P16, True)
        UR5.MoveL(ROTATE_P17, True)
        UR5.MoveL(ROTATE_P18, True)
        UR5.MoveL(ROTATE_P19, True)
        UR5.MoveL(ROTATE_P20, True)
        sleep(2) # wait for rotation DO NOT CHANGE TO WAIT!!!!!!!!!!!

        tls.student_tool_detach()
        if RUNMODE == RUNMODE_SIMULATE:
            RDK.Item("Show_Rancilio_Rancilio_Tool_Rotated", ITEM_TYPE_PROGRAM).RunCode()
            RDK.Item("Rancilio_Tool_(UR5)", ITEM_TYPE_TOOL).setVisible(False, False)
        sleep(5) # wait for tool attach DO NOT CHANGE TO WAIT!!!!!!!!!!!
        
        UR5.MoveL(RECEDE, True)
        wait(1)
    
    elif task == 'S':

        UR5.MoveJ([-77.820503, -81.776517, -71.118529, -117.103794, 90.001279, -222.820513], True)
        wait(1)
        UR5.MoveJ([-101.427954, -85.311136, -147.190228, -113.660092, -50.987148, -233.233272], True)
        wait(1)
        

        UR5.MoveJ(RECEDE, True)
        sleep(1)

        UR5.MoveL(ROTATE_P20, True)
        sleep(1)

        tls.student_tool_attach()
        if RUNMODE == RUNMODE_SIMULATE:
            RDK.Item("Hide_Rancilio_Rancilio_Tool_Rotated", ITEM_TYPE_PROGRAM).RunCode()
            RDK.Item("Rancilio_Tool_(UR5)", ITEM_TYPE_TOOL).setVisible(True, False)
        sleep(3) # wait for tool attach DO NOT CHANGE TO WAIT!!!!!!!!!!!

        UR5.MoveL(ROTATE_P19, True)
        UR5.MoveL(ROTATE_P18, True)
        UR5.MoveL(ROTATE_P17, True)
        UR5.MoveL(ROTATE_P16, True)
        UR5.MoveL(ROTATE_P15, True)
        UR5.MoveL(ROTATE_P14, True)
        UR5.MoveL(ROTATE_P13, True)
        UR5.MoveL(ROTATE_P12, True)
        UR5.MoveL(ROTATE_P11, True)
        UR5.MoveL(ROTATE_P10, True)
        UR5.MoveL(ROTATE_P9, True)
        UR5.MoveL(ROTATE_P8, True)
        UR5.MoveL(ROTATE_P7, True)
        UR5.MoveL(ROTATE_P6, True)
        UR5.MoveL(ROTATE_P5, True)
        UR5.MoveL(ROTATE_P4, True)
        UR5.MoveL(ROTATE_P3, True)
        UR5.MoveL(ROTATE_P2, True)
        UR5.MoveL(ROTATE_P1, True)
        UR5.MoveL(MOVE_UP, True)
        sleep(1)

        UR5.MoveL(MOVE_IN, True)
        sleep(1)

        UR5.MoveL(APPROACH, True)
        wait(1)

#-----------------Task O -----------------
# Use the Mazzer tool to unlock the Rancilio Scale.
def taskO():
    # RDK.Item("Reset_Simulation_L", ITEM_TYPE_PROGRAM).RunCode()
    UR5.MoveJ([-95.400000, -77.540000, -117.080000, -176.950000, -82.940000, -220.290000], True); wait(1)
    UR5.MoveJ([-95.400000, -78.000000, -72.000000, -176.950000, -82.940000, -220.290000], True); wait(1)
    tls.mazzer_tool_attach_l_ati(); wait(1)
    UR5.MoveJ([101.580000, -104.640000, 125.010000, -63.380000, -90.000000, -206.430000], True); wait(1)
    UR5.MoveJ([83.590000, -100.640000, 122.020000, -63.380000, -90.000000, -206.430000], True); wait(1)
    UR5.MoveJ([59.240000, -91.720000, 146.130000, -181.310000, -127.450000, -111.450000], True); wait(1)
    UR5.MoveJ([53.980720, -66.259331, 132.197818, -195.769912, -124.170633, -116.515229], True); wait(1)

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
    UR_T_DOWN = UR_T_RS * RS_T_LOCK * Trans(-22, 0, -13) * R_x * R_y * R_z * LOCK_T_MTT * TCP_T_MTT.inv()

    UR5.MoveL(UR_T_LOCK, True); wait(1)
    UR5.MoveL(UR_T_UNLOCK, True); wait(1)
    UR5.MoveL(UR_T_DOWN, True); wait(1)

    UR5.MoveJ([56.645269, -72.135768, 135.836747, -186.159332, -137.398484, -88.343337], True); wait(1)
    UR5.MoveJ([49.640000, -72.130000, 147.830000, -232.150000, -108.390000, -88.340000], True); wait(1)
    

#-----------------Task P -----------------
# Use the Mazzer tool to operate the Rancilio hot water switch until the scale reports
# 32±0.1g of water has been dispensed in the cup.
def taskP():
    UR5.MoveJ([19.772083, -94.234665, 148.124175, -233.889510, -50.237628, 50.000000], True); wait(1)
    UR5.MoveJ([10.270628, -81.986269, 135.465356, -232.969301, -40.617641, 49.317372], True); wait(1)
    UR5.MoveJ([17.309517, -76.270967, 127.831214, -231.155735, -47.689632, 49.388324], True); wait(1)

    rs_switch_local = point(*pointsList.loc[37-1,  ['X','Y','Z']])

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

    

    UR_T_SWITCH_ON = UR_T_RF * RS_T_SWITCH * Trans(4, 0, 5) * SWITCH_T_MTT * TCP_T_MTT.inv()
    UR_T_SWITCH_PUSH_ON = UR_T_RF * RS_T_SWITCH * Trans(-5, 0, 5) * SWITCH_T_MTT * TCP_T_MTT.inv()
    UR_T_SWITCH_OFF = UR_T_RF * RS_T_SWITCH * Trans(4,0,-12) * SWITCH_T_MTT * TCP_T_MTT.inv()
    UR_T_SWITCH_PUSH_OFF = UR_T_RF * RS_T_SWITCH * Trans(-5, 0, -12) * SWITCH_T_MTT * TCP_T_MTT.inv()

    UR5.MoveJ(UR_T_SWITCH_ON, True); wait(1)
    scale = define_scale("rancilio")
    scale.tare()
    g = scale.read()
    g = 0
    print(f"[INFO] Scale tared to {g:.1f} g")
    UR5.MoveL(UR_T_SWITCH_PUSH_ON, True); wait(1) #on
    UR5.MoveL(UR_T_SWITCH_ON, True); wait(1)
    UR5.MoveL(UR_T_SWITCH_OFF, True); wait(1)
    while True:
        g = scale.read()
        if g == -9999.9:
            print("[ERROR] Scale/broker not providing data"); break
        if g >= 31.9:
            UR5.MoveL(UR_T_SWITCH_PUSH_OFF, True)      # OFF
            print(f"[INFO] Scale reached {g:.1f} g — OFF pressed")
            break
        time.sleep(0.002)
        print(f"[INFO] Scale reading {g:.1f} g")
    UR5.MoveL(UR_T_SWITCH_OFF, True); wait(1)

    UR5.MoveJ([13.430525, -89.642548, 144.154300, -234.049205, -43.737082, 49.355533], True); wait(1)
 
 #

#-----------------Task Q -----------------
# Use the Mazzer tool to lock the Rancilio Scale.
def taskQ():

    UR5.MoveJ([59.240000, -91.720000, 146.130000, -181.310000, -127.450000, -111.450000], True); wait(1)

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


    UR_T_LOCK = UR_T_RS * RS_T_LOCK * Trans(-22,0, 0) * R_x * R_y * R_z * LOCK_T_MTT * TCP_T_MTT.inv()
    UR_T_UNLOCK = UR_T_RS * RS_T_LOCK * Trans(15, 0, 0) * R_x * R_y * R_z * LOCK_T_MTT * TCP_T_MTT.inv()
    UR_T_DOWN = UR_T_RS * RS_T_LOCK * Trans(15, 0, -11) * R_x * R_y * R_z * LOCK_T_MTT * TCP_T_MTT.inv()

    UR5.MoveL(UR_T_LOCK, True); wait(1)
    UR5.MoveL(UR_T_UNLOCK, True); wait(1)
    UR5.MoveL(UR_T_DOWN, True); wait(1)

    UR5.MoveJ([53.980720, -66.259331, 132.197818, -195.769912, -124.170633, -116.515229], True); wait(1)
    UR5.MoveJ([56.645269, -72.135768, 135.836747, -186.159332, -137.398484, -88.343337], True); wait(1)
    UR5.MoveJ([73.640000, -72.130000, 146.830000, -238.150000, -137.390000, -88.340000], True); wait(1)
    UR5.MoveJ([102.590000, -103.920000, 126.690000, -109.770000, -96.950000, -40.430000], True); wait(1)

    tls.mazzer_tool_detach_l_ati()
    wait(1)

#-----------------Task R ----------------- 
# Use the cup tool to carefully pick up the cup of coffee and place it in the customer zone.
def taskR():
    tls.cup_tool_attach_l_ati(); wait(0.5)

    theta_tool = np.deg2rad(-50)
    TCP_T_CT = Mat([
        [np.cos(theta_tool), -np.sin(theta_tool), 0, 0],
        [np.sin(theta_tool),  np.cos(theta_tool), 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])

    # UR5.MoveJ([18.226298, -110.846897, 151.663576, -40.816679, 108.226298, -220.000000], True); wait(1)

    RS_T_PAN = Mat([
        [1, 0, 0, rs_pan.x],
        [0, 1, 0, rs_pan.y],
        [0, 0, 1, rs_pan.z],
        [0, 0, 0, 1]
    ])

    PAN_T_CTS = Mat([
        [0, 0, 1, 0],
        [0, -1, 0, 0],   
        [1, 0, 0, 75], # maybe need to be 72 to make lower before pickup
        [0, 0, 0, 1]
    ])

    PAN_T_CTS_LEAVE = Mat([
        [0, 0, 1, -150],
        [0, -1, 0, 0],   
        [1, 0, 0, 75],
        [0, 0, 0, 1]
    ])


    UR_T_PAN = UR_T_RS * RS_T_PAN * PAN_T_CTS * CT_T_CTS.inv() * TCP_T_CT.inv()
    LIFT = UR_T_RS * RS_T_PAN * PAN_T_CTS * Trans(10,0,0) * CT_T_CTS.inv() * TCP_T_CT.inv()
    UR_T_PAN_LEAVE = UR_T_RS * RS_T_PAN * PAN_T_CTS_LEAVE * Trans(10,0,0) * CT_T_CTS.inv() * TCP_T_CT.inv()
    

    UR5.MoveJ(UR_T_PAN_LEAVE, True); wait(0.5)
    tls.cup_tool_open_ur5(); wait(0.5)
    UR5.MoveL(UR_T_PAN, True); wait(0.5)
    tls.cup_tool_shut_ur5(); wait(0.5)
    UR5.MoveL(LIFT, True); wait(0.5)
    UR5.MoveL(UR_T_PAN_LEAVE, True); wait(0.5)
    UR5.MoveJ([25.374648, -99.578830, 131.895649, -32.582202, 135.501399, -220.374762], True); wait(0.5)
    UR5.MoveJ([-11.879317, -77.260195, 119.788723, -42.648703, 115.245840, -220.285868], True); wait(0.5)
    UR5.MoveJ([-11.880448, -75.426698, 120.748909, -45.441303, 115.228971, -220.284042], True); wait(0.5)
    tls.cup_tool_open_ur5(); wait(0.5)
    UR5.MoveL([3.277943, -87.990803, 136.173591, -48.386893, 130.323602, -220.323163], True); wait(0.5)
    tls.cup_tool_shut_ur5(); wait(0.5)
    UR5.MoveJ([34.760620, -110.736455, 146.650013, -36.715921, 161.824914, -220.853287], True); wait(0.5)
    UR5.MoveJ([34.693116, -108.024412, 67.731473, 39.394032, 72.383944, -220.495582], True); wait(0.5)
    UR5.MoveJ([49.020000, -125.630000, 72.010000, 44.580000, 58.700000, -220.210000], True); wait(0.5)
    tls.cup_tool_detach_l_ati(); wait(0.5)
    UR5.MoveJ([180.000000, -90.000000, 90.000000, -90.000000, -90.000000, -90.000000], True); wait(0.5)


#-----------------Task S -----------------
# Remove the Rancilio tool from the group head.
# This task is combined with Task L as they both use the Rancilio tool rotations

#-----------------Task T -----------------
# Position the Rancilio tool over the Rancilio Tool Cleaner fixture silicone brush, and
# actuate for 5s.
def taskTU():

    UR5.MoveJ([-79.559553, -91.440692, -135.362355, -110.990637, -7.025162, -242.095521], True)
    wait(1)
    UR5.MoveJ([-76.079301, -83.297595, -125.585667, -142.556536, -11.314769, -223.896431], True)
    wait(1)
    UR5.MoveJ([-98.389316, -88.990429, -119.931453, -149.831556, -98.539191, -215.624382], True)
    wait(1)
    UR5.MoveJ([-104.838505, -89.727703, -114.297091, -154.749022, -104.972202, -38.392139], True)
    wait(1)

    PC_T_SILICONE = Mat([
                    [ 1,  0,  0,  pc_silicone_local.x],
                    [ 0,  1,  0,  pc_silicone_local.y],
                    [ 0,  0,  1,  pc_silicone_local.z],
                    [ 0,  0,  0,  1]   
    ])

    # UNDO the PC Frame roatation around the X axis (its weird)
    Rot_X = RotX(np.deg2rad(-theta_pc))

    SILICONE_T_RCEN = Mat([
                    [ 0,  1,  0,  0],
                    [ 0,  0,  -1,  0],
                    [ -1,  0,  0,  0],
                    [ 0,  0,  0,  1]   
    ])

    ANGLE_ADJUST = 0 #degree
    ANGLE_ADJUST = np.deg2rad(ANGLE_ADJUST)
    Basket_Flat_Angle = RT_Basket_rad + ANGLE_ADJUST

    # Rancilio Tool base to the basket centre with the basket angle applied
    RT_T_RCEN = Mat([
                    [ np.cos(Basket_Flat_Angle),  0,  np.sin(Basket_Flat_Angle),  RT_Basket_Center.x],
                    [ 0,  1,  0,                                          RT_Basket_Center.y],
                    [ -np.sin(Basket_Flat_Angle),  0,  np.cos(Basket_Flat_Angle), RT_Basket_Center.z],
                    [ 0,  0,  0,  1]   
    ])

    # accounts for tool 50 degree offset
    theta = np.deg2rad(50)
    RT_T_TCP = Mat([
                    [np.cos(theta), -np.sin(theta), 0, 0],
                    [np.sin(theta),  np.cos(theta), 0, 0],
                    [0, 0, 1, 0],
                    [0, 0, 0, 1]
    ])

    dx = 2 # 2 = 2mm to the left
    dy = -7 # -5 = 5mm away from robot

    APPROACH = UR_T_PC * PC_T_SILICONE * Rot_X * Trans(dx, dy, 0) * SILICONE_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveJ(APPROACH, True)
    wait(1)

    # Inside depth of basket is approx 22mm, add 4mm for pushing the brush down
    CLEAN = UR_T_PC * PC_T_SILICONE * Rot_X * Trans(dx, dy, -22-6) * SILICONE_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveL(CLEAN, True)
    sleep(5)  # wait for cleaning DO NOT CHANGE TO WAIT!!!!!!!!!!!

    RECEDE = UR_T_PC * PC_T_SILICONE * Rot_X * Trans(dx, dy, 30) * SILICONE_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveL(RECEDE, True)
    wait(1)

    PC_T_BRISTLE = Mat([
                    [ 1,  0,  0,  pc_bristle_local.x],
                    [ 0,  1,  0,  pc_bristle_local.y],
                    [ 0,  0,  1,  pc_bristle_local.z],
                    [ 0,  0,  0,  1]   
    ])

    APPROACH = UR_T_PC * PC_T_BRISTLE * Rot_X * Trans(dx, dy, 30) * SILICONE_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveJ(APPROACH, True)
    wait(1)

    APPROACH = UR_T_PC * PC_T_BRISTLE * Rot_X * Trans(dx, dy, 0) * SILICONE_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveJ(APPROACH, True)
    wait(1)

    # Inside depth of basket is approx 22mm, add 3mm for pushing the brush down
    CLEAN = UR_T_PC * PC_T_BRISTLE * Rot_X * Trans(dx, dy, -22-6) * SILICONE_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveL(CLEAN, True)
    sleep(5)  # wait for cleaning DO NOT CHANGE TO WAIT!!!!!!!!!!!

    RECEDE = UR_T_PC * PC_T_BRISTLE * Rot_X * Trans(dx, dy, 30) * SILICONE_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveL(RECEDE, True)
    wait(1)

    UR5.MoveJ([-89.318471, -66.314651, -131.290988, -164.026311, -89.594127, -40.451251], True)
    wait(1)

#-----------------Task V -----------------
# Return the Rancilio tool to the tool stand.
def taskV():

    tls.rancilio_tool_detach_r_ati()
    

#------------------------------- Run -----------------------------------------

taskA()
taskB()
taskC()
taskD()
taskE()
taskF()
taskGH()
taskI()
taskM() # out of alphabetical order
taskN() # out of alphabetical order
taskJ()
taskK()
taskLS('L')
taskO()
taskP() #scale working.
taskQ()
taskLS('S')
taskTU()
taskV()
taskR()