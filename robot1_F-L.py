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

#=========================== RoboDK bootstrap ================================
RUNMODE = RUNMODE_SIMULATE
RDK = Robolink()
RDK.setRunMode(RUNMODE)
UR5 = RDK.Item("UR5", ITEM_TYPE_ROBOT)
tls = tools.Tools(RDK)

def wait(t):
    if RUNMODE == RUNMODE_SIMULATE:
        sleep(t)
    # else: do nothing

#=========================== Data load =======================================

# pointsList = pd.read_excel(r"points.xlsx", sheet_name="robot_1")

filename = r"C:\Users\Windows\OneDrive - University of Canterbury\ENMT482\Robotics_Assignment_2\robodk_stations-master"
#import points
pointsList = pd.read_excel(fr"{filename}\points.xlsx", sheet_name="robot_1")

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

#============================== Rancilio tool ============================== 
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

TCP_T_BBT = Mat([
    [np.cos(theta_tool) , -np.sin(theta_tool), 0, float(RT_Ball_Bearing.x)],
    [np.sin(theta_tool) ,  np.cos(theta_tool), 0, float(RT_Ball_Bearing.y)],
    [0                  , 0                  , 1, float(RT_Ball_Bearing.z)],
    [0                  , 0                  , 0, 1                       ]
])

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

#======================= Mazzer scale transforms ===========================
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

#============================== Rancilio Frame Transforms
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

#======================= WDT Frame transforms ===========================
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

#======================= PUQ Frame transforms ===========================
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


#============================== Tasks ==============================
#-----------------Task F -----------------
# Remove the Rancilio tool from the Mazzer.
def taskF():

    tls.mazzer_tool_detach_l_ati()
    wait(1)

    UR5.MoveJ([93.92, -100.97, 123.30, -62.33, -19.99, -222.07], True)
    wait(1)
    
    UR5.MoveJ([110.92, -100.97, 147.30, -44.32, 62.01, -222.07], True)
    wait(1)

    UR5.MoveJ([143.438242, -76.834508, 133.042685, -56.312220, 113.333840, -220.257023], True) 
    wait(1)

    # Mazzer Scale to Ball bearing on scale
    MS_T_BBS = Mat([
                    [1 , 0, 0, ms_BB_local.x  ],
                    [0 , 1, 0, ms_BB_local.y  ],
                    [0 , 0, 1, ms_BB_local.z  ],
                    [0 , 0, 0, 1              ]   
    ])

    # Ball bearing on scale to Ball bearing on rancilio tool (align to Tool frame)
    BBS_T_BBT = Mat([
                    [ 0,  0,  1,  0],
                    [ 0, -1,  0,  0],
                    [ 1,  0,  0,  0],
                    [ 0,  0,  0,  1]   
    ])

    # Ball bearing on tool to rancilio tool
    RT_T_BBT = Mat([
                    [ 1,  0,  0,  RT_Ball_Bearing.x],
                    [ 0,  1,  0,  RT_Ball_Bearing.y],
                    [ 0,  0,  1,  RT_Ball_Bearing.z],
                    [ 0,  0,  0,  1]   
    ])

    RT_T_TC = Mat([
                    [ 1,  0,  0,  -5],
                    [ 0,  1,  0,  -4],
                    [ 0,  0,  1,  -3],
                    [ 0,  0,  0,  1]   
    ])

    # accounts for tool 50 degree offset
    theta = np.deg2rad(50)
    TC_T_TCP = Mat([
                    [np.cos(theta), -np.sin(theta), 0, 0],
                    [np.sin(theta),  np.cos(theta), 0, 0],
                    [0, 0, 1, 0],
                    [0, 0, 0, 1]
    ])

    # Approach inline FIRST but back 30mm
    APPROACH = UR_T_MS * MS_T_BBS * BBS_T_BBT * RT_T_BBT.inv() * RT_T_TC * Trans(0,0,-30) * TC_T_TCP
    UR5.MoveL(APPROACH, True)
    wait(1)

    # Insert
    UR_T_TCP = UR_T_MS * MS_T_BBS * BBS_T_BBT * RT_T_BBT.inv() * RT_T_TC * TC_T_TCP
    UR5.MoveL(UR_T_TCP, True)
    tls.student_tool_attach()
    sleep(1) # wait for tool attach DO NOT CHANGE TO WAIT!!!!!!!!!!!

    # Lift up
    RECEDE = UR_T_MS * MS_T_BBS * BBS_T_BBT * RT_T_BBT.inv() * RT_T_TC * Trans(20,0,-50) * TC_T_TCP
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

    UR5.MoveJ([157.80, -78.49, 88.38, -99.89, -90.19, -60.00], True)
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
    UR_T_SHUT_FIRM = UR_T_CD * CD_T_SHUT * Trans(0,0,-1) * TCP_T_MTT.inv()

    UR5.MoveL(UR_T_SHUT, True)
    wait(1)

    UR5.MoveL(UR_T_OPEN, True)
    if RUNMODE == RUNMODE_SIMULATE:
        RDK.Item("Show_Cup_Dispenser_Open", ITEM_TYPE_PROGRAM).RunCode()
    wait(1)

    UR5.MoveL(UR_T_SHUT_FIRM, True)
    UR5.MoveL(UR_T_SHUT, True)
    if RUNMODE == RUNMODE_SIMULATE:
        RDK.Item("Show_Cup_Dispenser_Shut", ITEM_TYPE_PROGRAM).RunCode()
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
                        [ 0,  1,  0,  0],
                        [ 1,  0,  0,  -2],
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
def taskL():

    # UR5.MoveJ([-38.202940, -83.582134, -152.003279, -121.361578, -128.163400, -218.112422], True)
    # wait(1)
    UR5.MoveJ([-140.410000, -79.470000, -154.950000, -122.980000, -111.350000, -219.060000], True)
    wait(1)
    UR5.MoveJ([-101.427954, -85.311136, -147.190228, -113.660092, -50.987148, -233.233272], True)
    wait(1)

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

    APPROACH = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(-45)) * Trans(100,0,-20) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveL(APPROACH, True)
    wait(1)

    MOVE_IN = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(-45)) * Trans(0,0,-20) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveL(MOVE_IN, True)
    wait(1)

    MOVE_UP = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(-45)) * Trans(0,0,0) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveL(MOVE_UP, True)
    wait(1)

    END_ANGLE = -10
    ROTATE_HALF = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad((-45+END_ANGLE)/2)) * Trans(0,0,0) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    ROTATE_IN = UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(END_ANGLE)) * Trans(0,0,0) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveC(ROTATE_HALF, ROTATE_IN, True)
    wait(1)

    tls.student_tool_detach()
    sleep(1) # wait for tool attach DO NOT CHANGE TO WAIT!!!!!!!!!!!
    if RUNMODE == RUNMODE_SIMULATE:
        RDK.Item("Show_Rancilio_Rancilio_Tool_Rotated", ITEM_TYPE_PROGRAM).RunCode()
        RDK.Item("Rancilio_Tool_(UR5)", ITEM_TYPE_TOOL).setVisible(False, False)
    
    RECEDE =UR_T_RF * RF_T_GROUP * RotZ(np.deg2rad(END_ANGLE)) * Trans(50,0,0) * GROUP_T_RCEN * RT_T_RCEN.inv() * RT_T_TCP
    UR5.MoveL(RECEDE, True)
    wait(1)
    


#------------------------------- Run -----------------------------------------

# taskF()
#taskGH()
# taskI()
#taskM()
# THEN TASK N then back to J
# taskJ()
# taskK()
taskL()