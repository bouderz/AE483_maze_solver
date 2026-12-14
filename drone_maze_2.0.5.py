###################################
# IMPORTS

import json
import os
from ae483.clients import QualisysClient
from ae483.myclients import MyCrazyflieClient
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils import uri_helper
from cflib.utils.multiranger import Multiranger as mr
from cflib.positioning.motion_commander import MotionCommander as mc
import logging
import time
import numpy as np

###################################
# PARAMETERS

# -- PROBABLY THE SAME FOR EVERY FLIGHT IN LABS 1-10 --

# Specify the uri of the drone to which you want to connect (if your radio
# channel is X, the uri should be 'radio://0/X/2M/E7E7E7E7E7')
uri = 'radio://0/37/2M/E7E7E7E7E7'

# Specify the name of the rigid body that corresponds to your active marker
# deck in the motion capture system. If your marker deck number is X, this name
# should be 'marker_deck_X'.
marker_deck_name = 'marker_deck_10'

# Specify the marker IDs that correspond to your active marker deck in the
# motion capture system. If your marker deck number is X, these IDs should be
# [X + 1, X + 2, X + 3, X + 4]. They are listed in clockwise order (viewed
# top-down), starting from the front.
marker_deck_ids = [11, 12, 13, 14]

# -- MAY CHANGE FROM FLIGHT TO FLIGHT --

# Specify whether or not to use the motion capture system
use_mocap = False

# Specify whether or not to use a custom controller
use_controller = True

# Specify whether or not to use a custom observer
use_observer = True


# Specify the name of the file in which to save flight data
data_filename = 'hardware_data.json'

# Specify the name of the file from which to read control gains, or None if
# this flight does not use a custom controller. This file is written by your
# design notebook.
gains_filename = 'gains.json' if use_controller else None

# Specify the variables you want to log at 100 Hz from the drone
variables = [
    # WHEN RUNNING DEFAULT CONTROLLER
    # State estimates
    'stateEstimate.x',
    'stateEstimate.y',
    'stateEstimate.z',
    'stateEstimate.yaw',
    'stateEstimate.pitch',
    'stateEstimate.roll',
    'stateEstimate.vx',
    'stateEstimate.vy',
    'stateEstimate.vz',
    'range.front',
    'range.back',
    'range.up',
    'range.left',
    'range.right',
    'range.zrange',
    # Desired position
    'ctrltarget.x',
    'ctrltarget.y',
    'ctrltarget.z',
    # WHEN RUNNING CUSTOM CONTROLLER
    # State
    'ae483log.p_x',
    'ae483log.p_y',
    'ae483log.p_z',
    'ae483log.psi',
    'ae483log.theta',
    'ae483log.phi',
    'ae483log.v_x',
    'ae483log.v_y',
    'ae483log.v_z',
    # Measurements
    'ae483log.w_x',
    'ae483log.w_y',
    'ae483log.w_z',
    'ae483log.n_x',
    'ae483log.n_y',
    'ae483log.r',
    'ae483log.a_z',
    # Desired position
    'ae483log.p_x_des',
    'ae483log.p_y_des',
    'ae483log.p_z_des',
    # Motor power commands
    'ae483log.m_1',
    'ae483log.m_2',
    'ae483log.m_3',
    'ae483log.m_4',
    # Additional
    'ae483log.num_tof',
    'ae483log.num_flow',
    # Battery
    'pm.vbat',
    'pm.state',
    'pm.batteryLevel',
    # Multiranger
    'ae483log.range_front',
    'ae483log.range_back',
    'ae483log.range_up',
    'ae483log.range_left',
    'ae483log.range_right'
]


###################################
# FLIGHT CODE

# Read control gains, if this flight uses a custom controller. The date is
# printed so that you notice if you are about to fly with gains from an
# earlier design that you forgot to export.
gains = None
gains_created = None
if gains_filename is not None:
    with open(gains_filename, 'r') as f:
        gains_file = json.load(f)
    gains = gains_file['gains']
    gains_created = gains_file['created']
    print(f'Using {len(gains)} gains from {gains_filename}, written {gains_created}')

# Create and start the client that will connect to the drone
drone_client = MyCrazyflieClient(
    uri,
    use_controller=use_controller,
    use_observer=use_observer,
    marker_deck_ids=marker_deck_ids if use_mocap else None,
    variables=variables,
)

# Create this now so that it always exists, even if we never get far enough to
# connect to the motion capture system
mocap_client = None

# Everything from here until "finally" is what happens during your flight. If
# anything goes wrong - including if you press Ctrl-C - the code in the
# "finally" block still runs, stopping the motors, disarming the drone, and
# disconnecting.



try:
    # Wait until the client is fully connected to the drone and until the state
    # estimate has had time to converge
    drone_client.wait_until_ready()

    # Send the control gains to the drone and confirm they arrived. This does
    # nothing if gains is None. It happens before the motion capture system is
    # started so that as little time as possible passes between the start of
    # motion capture data and the start of flight - the smaller that gap, the
    # easier it is to align the two sets of data afterward.
    drone_client.set_gains(gains)

    # Create and start the client that will connect to the motion capture system
    if use_mocap:
        mocap_client = QualisysClient([{'name': marker_deck_name, 'callback': None}])

    # Arm the drone. Brushless drones will not spin their motors until they are
    # armed. Brushed drones do not need to be armed, but arming them does no
    # harm, so the same flight code works for both.
    drone_client.arm()
    drone_client.stop(1.0)

    drone_client.move_smooth([0., 0., 0.], [0., 0., 0.5], 0.0, 0.25)
    drone_client.move(0.0, 0.0, 0.5, 0.0, 2.0)

    print('takeoff')


    r_c1 = 0.25 # collision radius
    r_c2 = r_c1+0.05 # radius for opening detection
    r_h = 0.02
    w = 0.2
    left =  drone_client.data['ae483log.range_left']['data'][0]
    right = drone_client.data['ae483log.range_right']['data'][0]
    front = drone_client.data['ae483log.range_front']['data'][0]
    back = drone_client.data['ae483log.range_back']['data'][0] 
    up = drone_client.data['ae483log.range_up']['data'][0]
    down = drone_client.data['ae483log.r']['data'][0]
    
    current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]])
    theta = np.deg2rad(drone_client.data['ae483log.theta']['data'][-1])
    phi = np.deg2rad(drone_client.data['ae483log.phi']['data'][-1])
    psi = np.deg2rad(drone_client.data['stateEstimate.yaw']['data'][-1])
    current_orient = np.array([[np.cos(psi),-np.sin(psi)],
                                [np.sin(psi),np.cos(psi)]])

    tolerance = 0.05 # defines how close we are to the end
    def move_local(current_pos,x,y,z,yaw,dt,psi,current_orient):
        PinWB = current_pos
        PinBA = np.array([x,y])
        RinWA = current_orient
        P_abomination = RinWA@PinBA
        P_fixed = np.array([P_abomination[0],P_abomination[1],PinWB[2]])
        P_des_W = PinWB+P_fixed
        drone_client.move(P_des_W[0],P_des_W[1],PinWB[2],(180.*psi/np.pi)+yaw,dt)
        
        
    height_tolerance = .05 #Chosen tollerance for height of maze walls
    z_max = 0.60 - height_tolerance #Height of maze walls
    hover_height = (1/2)*z_max #Standard height we hover/move at
    des_pos = [10,10,hover_height]
    z_min = .1 #closest our drone gets to the ground
    
    
    def check_vertical_route(drone_client, z_min, z_max, r_collision_front,front,cell,hover_height,current_pos,psi,current_orient):
             #checks if theres an opening above
        current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]])
        drone_client.move(current_pos[0],current_pos[1],z_max-0.1,0.0,3.0)
        current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]])
        drone_client.move(current_pos[0],current_pos[1],z_max,0.0,3.0)
        print('checking for an opening above')
        front = drone_client.data['ae483log.range_front']['data'][-1]
        if front > 0.8*r_collision_front: #if there is an opening, move forward a cell at max height allowed.
            print('found an opening and going up then forward')
            current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]])
            drone_client.move_smooth([current_pos[0],current_pos[1],current_pos[2]],[current_pos[0],current_pos[1],z_max],0.0,1.0)
            current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]])
            move_local(current_pos,cell,0.0,0.0,0.0,1.0,psi,current_orient)
            drone_client.move(current_pos[0],current_pos[1],hover_height,0.0,2.0)
        elif front <= 0.8*r_collision_front: #if there is no opening above, check if there is an opening below
            print('checking for lower opening')
            current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]])
            drone_client.move(current_pos[0],current_pos[1],z_min+0.4,0.0,2.0)
            current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]])
            drone_client.move(current_pos[0],current_pos[1],z_min+0.2,0.0,2.0) 
            current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]])
            drone_client.move(current_pos[0],current_pos[1],z_min+0.1,0.0,2.0)
            current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]])
            drone_client.move(current_pos[0],current_pos[1],z_min,0.0,5.0)   
            current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]])        
            front = drone_client.data['ae483log.range_front']['data'][-1]
            if front > 0.8*r_collision_front: #if there is an opening, move forward a cell at min height allowed.
                print('found an opening and going down then forward')
                current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]])
                move_local(current_pos,cell*2.25,0.0,0.0,0.0,3.0,psi,current_orient)
                current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]])
                drone_client.move(current_pos[0],current_pos[1],hover_height,0.0,2.0)
                current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]])

    
    def check_direction(drone_client,left,right,front,r_c1):
        if front>0.75*r_c1: 
            return ('forward')
        elif left>r_c1:
            return ('left')
        elif right>r_c1:
            return('right')
        else: #there must be three walls
            return('u-turn')
    
    def find_cell(left,right):
        cell = (left+right)/2
        print(f"cell {cell}")
        return cell
    
    def radii(cell,tolerance): #Radius for collision radius, radius for opening detection, and radius for pushing.
        print('radii')
        r_c1 = 1.0*cell+tolerance
        r_c2 = 1.0*cell+2*tolerance
        r_h = 0.15
        return r_c1,r_c2,r_h
    #'''
    def push(drone_client,r_h,left,right,front,back,cell): #If the drone is too close to a wall, push it away from the wall. This prevents collisions with the wall.
        if left<=r_h:
            move_local(-3*cell/4,0.0,0.0,0.0,1.0)
        elif right<=r_h:
            move_local(3*cell/4,0.0,0.0,0.0,1.0)
        elif front<=r_h:
            move_local(0.0,-3*cell/4.0,0.0,0.0,1.0)
        elif back<=r_h:
            move_local(0.0,3*cell/4,0.0,0.0,1.0)
    #'''
    def solve_maze(drone_client,left,right,front,back, current_pos,psi,theta,phi,target_pos,tolerance): #if the drone is not at the desired position, move it to the desired position.
        print(psi)
        left =  drone_client.data['ae483log.range_left']['data'][-1]
        right = drone_client.data['ae483log.range_right']['data'][-1]
        cell = find_cell(left,right)
        r_c1,r_c2,r_h = radii(cell,tolerance)
        print(abs(current_pos[0]-target_pos[0])>tolerance) #print for logging purposes, to see if the drone is at the desired position.
        print(abs(current_pos[1]-target_pos[1])>tolerance)
        print(abs(current_pos[2]-target_pos[2])>tolerance)
        while abs(current_pos[0]-target_pos[0])>2.0*tolerance or abs(current_pos[1]-target_pos[1])>2.0*tolerance or abs(current_pos[2]-target_pos[2])>2.0*tolerance: 
            print('while loop running') 
            print(f'psi:{psi}')
            left =  drone_client.data['ae483log.range_left']['data'][-1] #gather the most recent sensor data from the drone, to check for walls and openings.
            right = drone_client.data['ae483log.range_right']['data'][-1]
            front = drone_client.data['ae483log.range_front']['data'][-1]
            back = drone_client.data['ae483log.range_back']['data'][-1]
            up = drone_client.data['ae483log.range_up']['data'][-1]                
            down = drone_client.data['ae483log.r']['data'][-1]
            current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]]) #update position.
            theta = np.deg2rad(drone_client.data['ae483log.theta']['data'][-1])
            phi = np.deg2rad(drone_client.data['ae483log.phi']['data'][-1])
            psi = np.deg2rad(drone_client.data['stateEstimate.yaw']['data'][-1]) #update orientation.
            current_orient = np.array([[np.cos(psi),-np.sin(psi)],
                                            [np.sin(psi),np.cos(psi)]])
            print(f"left {left}")
            print(right)
            print(front)
            print(psi)
            dir = check_direction(drone_client,left,right,front,r_c1) #check which direction the drone should go, based on the sensor data and the collision radius.
            if left<=r_h:
                move_local(current_pos,0.0,-0.5*cell,0.0,0.0,3.0,psi,current_orient)
                print('pushing left')
            elif right<=r_h:
                move_local(current_pos,0.0,0.5*cell,0.0,0.0,3.0,psi,current_orient)
                print('pushing right')
            if front<=r_h:
                move_local(current_pos,-0.5*cell,0.0,0.0,0.0,3.0,psi,current_orient)
                print('pushing forward')
            elif back<=r_h:
                move_local(current_pos,0.5*cell,0.0,0.0,0.0,3.0,psi,current_orient)
                print('pushing back')
            print(f'opening at {dir}')
            if dir=='left': #turns left, updates its position and orientation, then moves forward a cell.
                print('going left')
                move_local(current_pos,0.0,0.0,0.0,90.,2.0,psi,current_orient)
                current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]])
                psi = np.deg2rad(drone_client.data['stateEstimate.yaw']['data'][-1])
                theta = np.deg2rad(drone_client.data['ae483log.theta']['data'][-1])
                phi = np.deg2rad(drone_client.data['ae483log.phi']['data'][-1])
                move_local(current_pos,1.5*cell,0.0,0.0,0.0,3.5,psi,current_orient)
            elif dir=='forward': #moves forward a cell.
                print('going forward')
                current_orient = np.array([[np.cos(psi),-np.sin(psi)],
                                                [np.sin(psi),np.cos(psi)]])
                move_local(current_pos,0.7*cell,0.0,0.0,0.0,2.5,psi,current_orient)
            elif dir=='right': #turns right, updates its position and orientation, then moves forward a cell.
                print('going right')
                move_local(current_pos,0.0,0.0,0.0,-90.,2.0,psi,current_orient)
                current_pos = np.array([drone_client.data['ae483log.p_x']['data'][-1],drone_client.data['ae483log.p_y']['data'][-1],drone_client.data['ae483log.p_z']['data'][-1]])
                psi = np.deg2rad(drone_client.data['stateEstimate.yaw']['data'][-1])
                theta = np.deg2rad(drone_client.data['ae483log.theta']['data'][-1])
                phi = np.deg2rad(drone_client.data['ae483log.phi']['data'][-1])
                current_orient = np.array([[np.cos(psi),-np.sin(psi)],
                                                [np.sin(psi),np.cos(psi)]])
                move_local(current_pos,1.5*cell,0.0,0.0,0.0,3.5,psi,current_orient)
            
            elif dir=='u-turn': #if there are walls in front, left, and right, check if there is an opening above or below. If there isn't, turn around and move forwardd a cell.
                print('checking vertical')
                check_vertical_route(drone_client,0.15,0.7,r_c1,front,cell,0.5,current_pos,psi,current_orient)
                
            time.sleep(0.05)
            
        
    solve_maze(drone_client,left,right,front,back,current_pos,psi,theta,phi,[0.0,-1.0,0.5],0.2)

    # Graceful landing
    drone_client.move(0.0, -1.0, 0.5, drone_client.data['stateEstimate.yaw']['data'][-1], 3.0)  
    drone_client.move_smooth([0.0, -1.0, 0.50], [0.0, -1.0, 0.10], drone_client.data['stateEstimate.yaw']['data'][-1], 0.80)
    drone_client.move(0.0, -1.0, 0.10, drone_client.data['stateEstimate.yaw']['data'][-1], 1.5)

    # Pause after landing
    drone_client.stop(1.0)
    
except KeyboardInterrupt:
    print('\nInterrupted - stopping the motors and saving whatever data were collected.')

finally:
    # Stop the motors, disarm, and disconnect from the drone. Each step is
    # guarded so that a failure in one of them cannot prevent the others - and,
    # in particular, cannot prevent your flight data from being saved.
    try:
        drone_client.close()
    except Exception as e:
        print(f'Error while closing the connection to the drone: {e}')

    # Disconnect from the motion capture system
    if mocap_client is not None:
        try:
            mocap_client.close()
        except Exception as e:
            print(f'Error while closing the connection to the motion capture system: {e}')

    # Assemble flight data from both clients. The gains are saved along with the
    # data, so that every flight says for itself which controller flew it.
    data = {}
    data['gains'] = drone_client.gains
    data['gains_created'] = gains_created if drone_client.gains is not None else None
    data['use_controller'] = use_controller
    data['drone'] = drone_client.data
    data['mocap'] = mocap_client.data.get(marker_deck_name, {}) if use_mocap and mocap_client is not None else {}
    data['bodies'] = mocap_client.data if use_mocap and mocap_client is not None else {}

    # Write flight data to a file. We write to a temporary file first and then
    # rename it, which is an operation the operating system does all at once.
    # That way, if anything interrupts the writing, you are left with your
    # previous data file rather than with a half-written one that cannot be
    # read at all.
    temporary_filename = data_filename + '.partial'
    with open(temporary_filename, 'w') as outfile:
        json.dump(data, outfile, sort_keys=False)
    os.replace(temporary_filename, data_filename)
    print(f'Wrote flight data to {data_filename}')
    
    # uv run ae483-reboot "radio://0/37/2M/E7E7E7E7E7"
    
    # mv hardware_data.json Run1.json
