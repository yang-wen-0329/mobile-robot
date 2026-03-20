#!/usr/bin/env python
import rospy
from std_msgs.msg import Int32

def callback(msg):
    rospy.loginfo("Received from Arduino: {}".format(msg.data))

def main():
    rospy.init_node("pi_node")

    pub = rospy.Publisher("number_in", Int32, queue_size=10)
    sub = rospy.Subscriber("number_out", Int32, callback)

    rate = rospy.Rate(1)  # 1 Hz
    while not rospy.is_shutdown():
        try:
            num = int(input("Enter a number: "))
            pub.publish(num)
        except ValueError:
            rospy.logwarn("Please enter a valid integer.")
        rate.sleep()

if __name__ == "__main__":
    main()

