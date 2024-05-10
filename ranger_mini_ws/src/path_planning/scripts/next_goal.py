import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped,PoseStamped
import tf
import time
from nav_msgs.msg import Path
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
import actionlib

global path_msg 
path_msg = None
global poses
poses = None


def PoseCallBack(msg:PoseWithCovarianceStamped):
    # rospy.loginfo("I heard:%s",Odom.data)
    x = msg.pose.pose.position.x
    y = msg.pose.pose.position.y
    z = msg.pose.pose.position.z
    orien_z = msg.pose.pose.orientation.z
    orien_w = msg.pose.pose.orientation.w
    data = str(x) + "," + str(y)+ "," + str(orien_z)+ "," + str(orien_w)
    print(data)
    # print("robot_x:%.2f,robot_y:%.2f",x,y)

def get_cover_path(path:Path):
    global path_msg 
    path_msg = path
    global poses
    poses=path.poses
    # print(len(poses))

    # self.width = msg.info.width
    # self.height = msg.info.height
    # self.origin_x=msg.info.origin.position.x
    # self.origin_y=msg.info.origin.position.y
    # self.resolution=msg.info.resolution

def goal_pose(pose:PoseStamped):
    goal_pose=MoveBaseGoal()
    goal_pose.target_pose.header.frame_id="map"
    goal_pose.target_pose.pose.position.x=pose.pose.position.x
    goal_pose.target_pose.pose.position.y=pose.pose.position.y
    goal_pose.target_pose.pose.position.z=pose.pose.position.z
 
    goal_pose.target_pose.pose.orientation.x=pose.pose.orientation.x
    goal_pose.target_pose.pose.orientation.y=pose.pose.orientation.y
    goal_pose.target_pose.pose.orientation.z=pose.pose.orientation.z
    goal_pose.target_pose.pose.orientation.w=pose.pose.orientation.w
    return goal_pose



if __name__ == "__main__":
    # rospy.init_node("next_goal",anonymous=True)
    # robot=robotState()
    # sub = rospy.Subscriber("/amcl_pose",PoseWithCovarianceStamped,PoseCallBack,queue_size=10)
    # # Odom=Odometry()
    # # while not rospy.is_shutdown():
    # #     Odom1=rospy.wait_for_message("/odom", Odometry,timeout=None)
    # #     print("robot_x:%.2f,robot_y:%.2f,robot_vx:%.2f,robot_rz:%.2f",Odom1.pose.pose.position.x,Odom1.pose.pose.position.y,Odom1.pose.pose.position.z)
    # rospy.spin()

    rospy.init_node('next_goal')
    cover_path_topic="coverPath"
    rospy.Subscriber(cover_path_topic, Path, get_cover_path)
    print("正在等待接受规划路径....")
    while(not path_msg):
        continue
    print("接收到规划路径，长度为",len(poses))


    # listener = tf.TransformListener() #开始监听tf
    # while not rospy.is_shutdown():
    #      try:
    #          (trans,rot) = listener.lookupTransform('map', 'base_link', rospy.Time(0)) #获取'base_link'相对于'map'的坐标变换，返回两个列表
    #      except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
    #          continue
    #      print('position',trans)
    #      print('orient',rot)
    #      time.sleep(0.5)
    
    client=actionlib.SimpleActionClient('move_base',MoveBaseAction)
    client.wait_for_server()
    while not rospy.is_shutdown():
        for pose in poses:
            goal=goal_pose(pose)
            client.send_goal(goal)
            client.wait_for_result()
    