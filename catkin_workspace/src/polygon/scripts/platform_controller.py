#!/usr/bin/env python3
import math
import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelState
from std_msgs.msg import Float64

def main():
    rospy.init_node('platform_controller'); route=rospy.get_param('~route'); lo=rospy.get_param('~speed_min',.1); hi=rospy.get_param('~speed_max',.3); period=rospy.get_param('~period',20.)
    assert .1<=lo<=hi<=.3 and period>0 and len(route)>=2
    edges=list(zip(route,route[1:]+route[:1])); lengths=[math.dist(a,b) for a,b in edges]; total=sum(lengths); assert min(lengths)>0
    rospy.wait_for_service('/gazebo/set_model_state'); service=rospy.ServiceProxy('/gazebo/set_model_state',SetModelState); pub=rospy.Publisher('/platform/speed',Float64,queue_size=10); rate=rospy.Rate(30); start=last=rospy.get_time(); distance=0.
    while not rospy.is_shutdown():
        now=rospy.get_time(); t=now-start; speed=(lo+hi)/2+(hi-lo)/2*math.sin(2*math.pi*t/period); distance=(distance+speed*max(0,now-last))%total; last=now; d=distance
        for (a,b),length in zip(edges,lengths):
            if d<=length: break
            d-=length
        u=d/length; yaw=math.atan2(b[1]-a[1],b[0]-a[0]); s=ModelState(); s.model_name='mobile_platform'; s.reference_frame='world'; s.pose.position.x=a[0]+u*(b[0]-a[0]); s.pose.position.y=a[1]+u*(b[1]-a[1]); s.pose.orientation.z=math.sin(yaw/2); s.pose.orientation.w=math.cos(yaw/2)
        try:
            result=service(s)
            if result.success: pub.publish(speed)
            else: rospy.logwarn_throttle(2,result.status_message)
        except rospy.ServiceException as exc: rospy.logwarn_throttle(2,str(exc))
        rate.sleep()
if __name__=='__main__': main()
