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
        self.L = 0.2
        self.Dsec = 0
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

    def opt_speed(self):
        L_max = 7
        if self.L >= L_max:
            return 100
        speed = 35.8 - 31.5*np.cos((((self.L - 0.835)**2)*np.pi)/(L_max))

        #print(speed)
        return speed
    
    def preprocess_lidar(self, ranges, angle_incr, angle_min):
        proc_ranges = np.array(ranges)
        L = []
        i_min = int((angle_min-np.pi/8)/angle_incr)
        i_max = i_min + int(np.pi/(4*angle_incr))
        #print(angle_min)
        #print(i_min, i_max)

        for k in range(i_min, i_max):
            
            if(math.isnan(proc_ranges[k])):
                L.append(7)
            
            else:
                L.append(proc_ranges[k])

        return L
    
    def lidar_callback(self, lidar_msg):
        angle_incr = lidar_msg.angle_increment
        angle_min = lidar_msg.angle_min
        data = lidar_msg.ranges
        ranges = self.preprocess_lidar(data, angle_incr, angle_min)

        m = 0
        min = ranges[0]
        for x in ranges:
            m += x/len(ranges)
            if x < min:
                min = x

        self.L = m*0.485
        #print(self.L)

    def pose_callback(self, pose_msg):
        
        x = pose_msg.pose.position.x
        y = pose_msg.pose.position.y

        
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
        if self.wp >= len(tab):
            self.wp = 0
        dist2 = (tab[self.wp][0]-x) ** 2 + (tab[self.wp][1]-y)**2 
        
        while dist2 <= self.L**2:
            self.wp += 10
            dist2 = ((tab[self.wp][0]-x) ** 2 + (tab[self.wp][1]-y)**2 )

            if self.wp >= len(tab) - 11:
                for k in range (0, len(tab), 200):
                    vect = (tab[k][0]-x, tab[k][1]-y)
                    a = abs(theta - np.arctan2(float(vect[0]), float(vect[1])))
                    #print((tab[self.wp][0]-x)**2 + (tab[self.wp][1] - y)**2)
                    if (vect[0] ** 2 + vect[1]**2 ) < ((tab[self.wp][0]-x)**2 + (tab[self.wp][1] - y)**2) and a < np.pi/2:
                        self.wp = k
                break
                
        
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
       
        speed = self.opt_speed()
        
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