#include <ros.h>
#include <std_msgs/Int32.h>

ros::NodeHandle nh;

std_msgs::Int32 result_msg;

ros::Publisher pub("number_out", &result_msg);

void numberCallback(const std_msgs::Int32& msg) {
  int result = msg.data * 2;
  result_msg.data = result;
  pub.publish(&result_msg);
}

ros::Subscriber<std_msgs::Int32> sub("number_in", &numberCallback);


void setup() {
  nh.initNode();
  nh.subscribe(sub);
  nh.advertise(pub);
}

void loop() {
  nh.spinOnce();
  delay(10);
}

