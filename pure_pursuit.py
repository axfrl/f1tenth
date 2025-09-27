#!/usr/bin/env python3
import rospy
import csv
import tf
import math
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
import numpy as np
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, LaserScan
from ackermann_msgs.msg import AckermannDriveStamped, AckermannDrive

class PurePursuit(object):
    """
    The class that handles pure pursuit.
    """
    def __init__(self):
        drive_topic = '/nav'
        pose_topic = '/odom'
        lidarscan_topic = '/scan'

        self.data = []
        self.count = 0
        self.wp = 0

        Hdata = []
        
        with open('/home/axfrl/catkin_ws/src/f1tenth_labs/waypoint_logger/WayPoint.csv', newline='') as f:
            reader = csv.reader(f)
            for row in reader:
                Hdata.append([float(row[0]), float(row[1])])
        

        for k in range(len(Hdata)):
            self.data.append(Hdata[k])

        self.data = np.array(self.data)

        self.lidar_sub = rospy.Subscriber(lidarscan_topic, LaserScan, self.lidar_callback)
        self.pose_sub = rospy.Subscriber("/gt_pose", PoseStamped, self.pose_callback)
        self.drive_pub = rospy.Publisher(drive_topic, AckermannDriveStamped, queue_size = 10)

    def opt_speed(self, angle):
        theta = abs(angle*180/np.pi)

        a = 1/1500
        b = -19/300
        c = 2

        return a*theta**2 + b*theta + c
    
    def pose_callback(self, pose_msg):
        
        x = pose_msg.pose.position.x
        y = pose_msg.pose.position.y

        L = 2.0
        
        tab = np.array(self.data)
        quaternion = np.array([pose_msg.pose.orientation.x,
                         pose_msg.pose.orientation.y,
                         pose_msg.pose.orientation.z,
                         pose_msg.pose.orientation.w])
        #print([x, y])
        #print(quaternion)
        theta = tf.transformations.euler_from_quaternion(quaternion)[2]
        #print(theta)
        # Initialisation : on trouve le point du chemin le plus proche
        #print(self.count)
        if self.count == 0:
            for k in range (0, len(tab), 100):
                vect = (tab[k][0]-x, tab[k][1]-y)
                a = abs(theta - np.arctan2(float(vect[0]), float(vect[1])))
                #print((tab[self.wp][0]-x)**2 + (tab[self.wp][1] - y)**2)
                if (vect[0] ** 2 + vect[1]**2 ) < ((tab[self.wp][0]-x)**2 + (tab[self.wp][1] - y)**2) and a < np.pi/2:
                    self.wp = k
                    #print("ok")
            self.count = 1
        #print(self.count)
        #print(self.wp)
        
        dist2 = (tab[self.wp][0]-x) ** 2 + (tab[self.wp][1]-y)**2 
        
        while dist2 <= L**2:
            self.wp += 1
            dist2 = ((tab[self.wp][0]-x) ** 2 + (tab[self.wp][1]-y)**2 )

            if self.wp >= len(tab) - 2:
                print("searching new point")
                for k in range (0, len(tab), 100):
                    vect = (tab[k][0]-x, tab[k][1]-y)
                    a = abs(theta - np.arctan2(float(vect[0]), float(vect[1])))
                    #print((tab[self.wp][0]-x)**2 + (tab[self.wp][1] - y)**2)
                    if (vect[0] ** 2 + vect[1]**2 ) < ((tab[self.wp][0]-x)**2 + (tab[self.wp][1] - y)**2) and a < np.pi/2:
                        self.wp = k
        
        k = self.wp
        target_vector_abs = (float(tab[k][0]-x), float(tab[k][1]-y))

        c = np.cos(theta)
        s = np.sin(theta)

        Rotat = np.array([[c, -s],[s, c]])
        

        #target_vector[0] = target_vector_abs[0] * np.cos(theta) + target_vector_abs[1]* np.sin(theta)
        #target_vector[1] = target_vector_abs[1]*np.cos(theta) - target_vector_abs[0]*np.sin(theta)

        target_vector = np.dot(target_vector_abs, Rotat)

        if target_vector[0] == 0 :
            steering_angle = np.pi/2*math.sign(target_vector[1])
        else:
            steering_angle = math.atan(target_vector[1]/target_vector[0])
        if steering_angle < -0.4189 :
            steering_angle = -0.4189
        if steering_angle > 0.4189 :
            steering_angle = 0.4189
       
        speed = self.opt_speed(steering_angle)
        
        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = rospy.Time.now()
        drive_msg.drive.steering_angle = steering_angle
        drive_msg.drive.speed = speed
        self.drive_pub.publish(drive_msg)


def main():
    rospy.init_node('pure_pursuit_node')
    pp = PurePursuit()
    rospy.spin()
if __name__ == '__main__':
    main()