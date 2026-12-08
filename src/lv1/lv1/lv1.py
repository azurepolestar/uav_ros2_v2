#! /usr/bin/python3
import os
import time
import math
import csv
import numpy as np

from lv1.utils import *
from lv1.nodes import *

import threading

def sync_process(ros_node):

    ros_node.connect()
    '''
    while (ros_node.voltage < 11.40):
        print("Current voltage: ", ros_node.voltage)
        time.sleep(0.1)
    '''

    ros_node.offboard_arm()

    '''
    path_points = []
    knots = [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 7, 7, 7]

    path_points.append([0.0, 0.0, 1.0])
    path_points.append([2.0, 0.0, 1.0])
    path_points.append([2.0, 2.0, 1.0])
    path_points.append([4.0, 2.0, 1.0])
    path_points.append([4.0, 4.0, 1.0])
    path_points.append([2.0, 4.0, 1.0])
    path_points.append([0.0, 4.0, 1.0])
    path_points.append([2.0, 3.0, 1.0])
    path_points.append([0.0, 2.0, 1.0])
    path_points.append([0.0, 0.0, 1.0])

    ros_node.path_points = np.array(path_points)
    ros_node.knots = np.array(knots) * 3.0
    

    path_points = []
    knots = [0, 0, 0, 0, 1, 2, 2, 2, 2]

    path_points.append([0.0, 0.0, 1.0])
    path_points.append([0.0, 1.0, 1.0])
    path_points.append([0.0, 1.0, 2.0])
    path_points.append([0.0, 1.0, 2.0])
    path_points.append([0.0, 0.0, 1.0])

    ros_node.path_points = np.array(path_points)
    ros_node.knots = np.array(knots) * 8.0
    '''

    fp = open('./log_p.csv', mode='w', newline='', encoding='utf-8')
    fv = open('./log_v.csv', mode='w', newline='', encoding='utf-8')

    writer_pos = csv.writer(fp)
    writer_pos.writerow(['time', 'x1', 'y1', 'z1', 'x2', 'y2', 'z2'])

    writer_vel = csv.writer(fv)
    writer_vel.writerow(['time', 'x1', 'y1', 'z1', 'x2', 'y2', 'z2'])

    ros_node.global_flag = 1

    t0 = ros_node.get_current_time()
    last_pos = np.zeros(3)
    last_psi = 0.
    while rclpy.ok():
        t = ros_node.get_current_time()
        t_now = round(t - t0, 4)
        ros_node.n += 1
        if ros_node.n % 100 == 0:
            print("MODE: ", ros_node.global_flag, 'time: ', t_now,
                    " X: ", ros_node.uav_odom.pose.pose.position.x,
                    " Y: ", ros_node.uav_odom.pose.pose.position.y,
                    " Z: ", ros_node.uav_odom.pose.pose.position.z,
                    " Angle: ", ros_node.att[2])
            print(" Xp: ", ros_node.input_pos[0],
                    " Yp: ", ros_node.input_pos[1],
                    " Zp: ", ros_node.input_pos[2],
                    " tp: ", ros_node.acc_t)

        if time.time() - ros_node.last_vio_time > 0.5 and ros_node.last_vio_time > 1e-9:
            print("VIO lost")
            ros_node.global_flag = -1

        if ros_node.global_flag == -1:
            ros_node.switch_stabilized()
            break
        elif ros_node.global_flag == 1:  # approaching
            
            if ros_node.path_tracking(np.array([[0., 0., 0.], [0., 0., 0.], [0., 0., 0.33], [0., 0., 0.66], [0., 0., 1.0], [0., 0., 1.0]]), \
                                        np.array([0., 0., 0., 0., 0., 0.]), \
                                        np.array([0., 0., 0., 0., 2., 4., 6., 6., 6., 6.]) + t0, \
                                        ros_node.get_current_time()) == 999 or len(ros_node.path_points) != 0:
                ros_node.global_flag =  2  
                               
            '''
            if ros_node.path_tracking(np.array([[0., 0., 0.], [0., 0., 0.33], [0., 0., 0.66], [0., 0., 1.0]]), \
                                        np.array([0., 0., 0., 0.]), \
                                        np.array([0., 0., 0., 0., 3., 3., 3., 3.]) + t0, \
                                        ros_node.get_current_time()) == 1:# and \
                                        #np.linalg.norm(ros_node.vel) < 0.2 and dist(ros_node.pos, np.array([0., 0., 1.])) < 0.2:
                ros_node.knots += ros_node.get_current_time()
                ros_node.global_flag =  2
            '''
            

            if ros_node.n % 20 == 0:
                writer_pos.writerow([t, ros_node.input_pos[0], ros_node.input_pos[1], ros_node.input_pos[2],
                                    ros_node.pos[0], ros_node.pos[1], ros_node.pos[2]])
                writer_vel.writerow([t, ros_node.input_vel[0], ros_node.input_vel[1], ros_node.input_vel[2],
                                    ros_node.vel[0], ros_node.vel[1], ros_node.vel[2]])
                                    
        elif ros_node.global_flag == 2:  # control
            if ros_node.path_tracking(ros_node.path_points, ros_node.azimuths, ros_node.knots, ros_node.get_current_time()) == 1:
                ros_node.global_flag = 3
                last_pos = ros_node.pos
                last_psi = ros_node.att[2]
            if ros_node.n % 20 == 0:
                writer_pos.writerow([t, ros_node.input_pos[0], ros_node.input_pos[1], ros_node.input_pos[2],
                                    ros_node.pos[0], ros_node.pos[1], ros_node.pos[2]])
                writer_vel.writerow([t, ros_node.input_vel[0], ros_node.input_vel[1], ros_node.input_vel[2],
                                    ros_node.vel[0], ros_node.vel[1], ros_node.vel[2]])
        elif ros_node.global_flag == 3:  # finish, back to position
            last_pos[2] = last_pos[2] - ros_node.dt * 0.5
            '''
            ros_node.pose.pose.position.x = ros_node.path_points[-1][0] #ros_node.uav_odom.pose.pose.position.x
            ros_node.pose.pose.position.y = ros_node.path_points[-1][1] #ros_node.uav_odom.pose.pose.position.y
            ros_node.pose.pose.position.z = last_pos[2] 
            cmd_q = euler2quaternion(np.array([0., 0., last_psi]))
            ros_node.pose.pose.orientation.x = cmd_q[0]
            ros_node.pose.pose.orientation.y = cmd_q[1]
            ros_node.pose.pose.orientation.z = cmd_q[2]
            ros_node.pose.pose.orientation.w = cmd_q[3]
            ros_node.local_pos_pub.publish(ros_node.pose)
            '''

            ros_node.landing(np.array([ros_node.path_points[-1][0], ros_node.path_points[-1][1], last_pos[2]]), -0.5, last_psi)

            actual_z = ros_node.uav_odom.pose.pose.position.z
            if (actual_z - last_pos[2] > 0.5):
                break
        else:
            print('working mode error...')
            break

        ros_node.get_clock().sleep_for(rclpy.duration.Duration(seconds=ros_node.dt))

    fp.close()
    fv.close()


def main(args=None):
    rclpy.init(args=args)

    ros_node = ROSNode('mavros_node')
    print("Start time: ", ros_node.get_current_time())

    sync_thread = threading.Thread(target=sync_process, args=(ros_node, ))
    sync_thread.start()

    rclpy.spin(ros_node)

    rclpy.shutdown()


if __name__ == "__main__":
    main()
