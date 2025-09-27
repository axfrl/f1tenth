#!/usr/bin/env python3
from __future__ import print_function
import sys
import math
import numpy as np

#ROS Imports
import rospy
from sensor_msgs.msg import Image, LaserScan
from ackermann_msgs.msg import AckermannDriveStamped, AckermannDrive

class reactive_follow_gap:
    def __init__(self):
        #Topics & Subscriptions,Publishers
        lidarscan_topic = '/scan'
        drive_topic = '/nav'

        #drive_topic = '/vesc/ackermann_cmd_mux/input/navigation'

        self.lidar_sub = rospy.Subscriber(lidarscan_topic, LaserScan, self.lidar_callback)
        self.drive_pub = rospy.Publisher(drive_topic, AckermannDriveStamped, queue_size = 10)
    
    def preprocess_lidar(self, ranges, angle_incr, angle_min):
        """ Preprocess the LiDAR scan array. Expert implementation includes:
            1.Setting each value to the mean over some window
            2.Rejecting high values (eg. > 3m)
        """

        proc_ranges = np.array(ranges)
        L = []
        i_min = int((angle_min-np.pi/4)/angle_incr)
        i_max = i_min + int(np.pi/(2*angle_incr))
        #print(angle_min)

        for k in range(i_min, i_max, 2):
            
            if(math.isnan(proc_ranges[k])):
                L.append(7)
            
            else:
                L.append(proc_ranges[k])

        return L

    def find_max_gap(self, free_space_ranges):
        """ Return the start index & end index of the max gap in free_space_ranges
        """
        i = 0
        n = 0
        start = 0
        end = 0
        
        while(i < len(free_space_ranges)):
            if(free_space_ranges[i] > 0):
                a = i
                i += 1
                n = 1
                while(i < len(free_space_ranges) and free_space_ranges[i] > 0):
                    i += 1
                    n += 1
                
                if(n > (end - start)):
                    start = a
                    end = i
                
                n = 0
                
            else:
                i += 1

        return start, end
    
    
    def find_best_point(self, start_i, end_i, ranges):
        """Start_i & end_i are start and end indicies of max-gap range, respectively
        Return index of best point in ranges
	Naive: Choose the furthest point within ranges and go there
        """
        # on va calculer la moyenne de l'angle de la suite pondéré par la distance

        #m = (end_i+start_i)//2
        m = 0
        sum = 0
        for k in range(start_i, end_i):
            sum += ranges[k]

        for k in range(start_i, end_i):
            m += k*ranges[k]/sum

        return int(m)
    
    def opt_speed(self, angle):
        theta = abs(angle*180/np.pi)

        a = 1/1500
        b = -19/300
        c = 2

        return a*theta**2 + b*theta + c

    def lidar_callback(self, data):
        """ Process each LiDAR scan as per the Follow Gap algorithm & publish an AckermannDriveStamped Message
        """
        ranges = data.ranges
        angle_incr = data.angle_increment
        angle_min = data.angle_min

        proc_ranges = self.preprocess_lidar(ranges, angle_incr, angle_min)
    
        #Find closest point to LiDAR
        
        m = min(proc_ranges)
        i = proc_ranges.index(m)

        #Eliminate all points inside 'bubble' (set them to zero) 

        r = 0.3
        
        for k in range(len(proc_ranges)):
            nrm = np.sqrt(m**2 * np.sin((k-i)*angle_incr)**2 + (proc_ranges[k] - np.cos((k-i)*angle_incr)*m)**2)
            
            if(nrm <= r):
                proc_ranges[k] = 0
            
        #Find max length gap 

        start, end = self.find_max_gap(proc_ranges)
        
        #Find the best point in the gap 

        ibp = self.find_best_point(start, end, proc_ranges)
        angle = 2 * ibp*angle_incr - np.pi/4
        speed = 0
        
        speed = self.opt_speed(angle)

        #print(speed)
        #RAJOUTER UNE MESURE D'URGENCE SI LA DIST_MAX EST INF A ~2M!!!!!!!
        #print(ranges[len(ranges)//2])
        if ranges[len(ranges)//2] < 1.5:
            angle = np.pi/4
            speed = 0.5
        
        #Publish Drive message
        
        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = rospy.Time.now()
        drive_msg.header.frame_id = "laser"
        drive_msg.drive.steering_angle = angle
        drive_msg.drive.speed = speed
        self.drive_pub.publish(drive_msg)


def main(args):
    rospy.init_node("FollowGap_node", anonymous=True)
    rfgs = reactive_follow_gap()
    rospy.sleep(0.1)
    rospy.spin()

if __name__ == '__main__':
    main(sys.argv)
