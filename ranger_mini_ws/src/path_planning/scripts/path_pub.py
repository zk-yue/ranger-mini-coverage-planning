import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path
import time
import pickle
import math
import numpy as np
from scipy.spatial.transform import Rotation as R
from nav_msgs.srv import GetMap
from nav_msgs.msg import OccupancyGrid

# class path_pub():
#     def __init__(self):
#          #初始化ROS节点
#         rospy.init_node("Astar_globel_path_planning",anonymous=True)
#         #获取初始位置self.init_x,self.init_y
#         self.getIniPose()
#         print("以获得初始位置")

#     def getIniPose(self):
#         '''
#             获取初始坐标点
#         '''
#         self.IniPose = rospy.wait_for_message("/odom", Odometry,timeout=None) # 半阻塞
#         self.init_x = self.IniPose.pose.pose.position.x
#         self.init_y = self.IniPose.pose.pose.position.y

#         self.init_quaternions_x = self.IniPose.pose.pose.orientation.x
#         self.init_quaternions_y = self.IniPose.pose.pose.orientation.y
#         self.init_quaternions_z = self.IniPose.pose.pose.orientation.z
#         self.init_quaternions_w = self.IniPose.pose.pose.orientation.w
        
#     def pubPath(self):
#         AstarPath = rospy.Publisher("AstarPath",Path,queue_size=15)
#         init_path = Path()

#         #设置发布频率
#         rate = rospy.Rate(200)
        
#         for i in range(len(self.pathList)):

#             init_path.header.stamp = rospy.Time.now()
#             init_path.header.frame_id = "map"

#             current_point = PoseStamped()
#             current_point.header.frame_id = "map"
#             current_point.pose.position.x = pixwidth - self.pathList[i][0]*self.resolution
#             current_point.pose.position.y = self.pathList[i][1]*self.resolution - pixheight
#             current_point.pose.position.z = 0
#             #角度
#             current_point.pose.orientation.x = 0
#             current_point.pose.orientation.y = 0
#             current_point.pose.orientation.z = 0
#             current_point.pose.orientation.w = 1

#             init_path.poses.append(current_point)
#             #发布消息
#             AstarPath.publish(init_path)

#             rate.sleep()
#             i += 1
#         time.sleep(0.5)

def RPY2Quar(roll,pitch,yaw):
    rotation_matrix = R.from_euler('XYZ', [roll, pitch, yaw], degrees=False).as_matrix()
    # 使用旋转矩阵创建四元数
    quaternion = R.from_matrix(rotation_matrix).as_quat() # x, y, z, w
    # print("欧拉角:", [roll, pitch, yaw])
    # print("对应的四元数:", quaternion)
    return quaternion

def dirvec2theta(dir): 
    base=np.array([0,1])                                   #向量a                             #向量b
    cost=np.dot(base,dir)/(np.linalg.norm(base)*np.linalg.norm(dir))
    theta=np.arccos(cost)
    if dir[0]<0:
        theta=2*np.pi-theta
    # print("theta:",theta)
    return theta

def get_map_info(msg:OccupancyGrid):
    """
    获得地图尺寸分辨率信息，方便像素到地图坐标变换
    """
    width = msg.info.width
    height = msg.info.height
    resolution=msg.info.resolution
    # print("width:",self.width)
    # print("height:",self.height)
    # print("resolution:",self.resolution)
    return [width, height, resolution]


class Map(object):
    def __init__(self):
        """
        获得地图信息
        """
        self.occupancygrid_msg = None
        self.width = None
        self.height = None
        self.resolution=None
        self.origin_x=None
        self.origin_y=None
        costmap_topic = "/map"
        rospy.Subscriber(costmap_topic, OccupancyGrid, self.get_map_info)

    def get_map_info(self, msg):
        """
        costmap subscriber's callback function.
        """
        self.occupancygrid_msg = msg
        self.width = msg.info.width
        self.height = msg.info.height
        self.origin_x=msg.info.origin.position.x
        self.origin_y=msg.info.origin.position.y
        self.resolution=msg.info.resolution

if __name__ == "__main__":
    # 发布路径
    #初始化ROS节点
    rospy.init_node("path_pub",anonymous=True)

    mapInfo=Map()
    while(not mapInfo.occupancygrid_msg):
        continue
    print("地图信息:",mapInfo.height,mapInfo.width,mapInfo.resolution)

    with open('./src/path_planning/scripts/pathRecording.pickle', 'rb') as file2:
        pathRecording = pickle.load(file2)
    with open('./src/path_planning/scripts/param_transfer.pickle', 'rb') as file3:
        param = pickle.load(file3)

    # print(param)
    grid_width=param['grid_width']
    grid_hieght=param['grid_hieght']
    grid_map=param['grid_map']
    # print(grid_width,grid_hieght,grid_map) 
    # print(grid_map.shape)
    [num_rows,num_cols]=grid_map.shape
    print("num_rows",num_rows,"num_cols",num_cols)
    # 由于生成栅格地图时向下取整，会导致像素坐标偏移
    shift_height=mapInfo.height-num_rows*grid_hieght
    shift_width=mapInfo.width-num_cols*grid_width
    print("shift_height",shift_height,"shift_width",shift_width)
    # num_rows = map_height // grid_hieght # 向下取整
    # num_cols = map_width // grid_width

    print(len(pathRecording))
    pathPlanList=[]
    for i in range(len(pathRecording)):
        current_point = PoseStamped()
        current_pose = Pose()
        # current_pose.position.x =pathRecording[i].position[1]
        # current_pose.position.y =pathRecording[i].position[0]
        # 转换到地图坐标系
        current_pose.position.x = ((pathRecording[i].position[1] )*grid_hieght + shift_height) *mapInfo.resolution + mapInfo.origin_x
        current_pose.position.y = ((pathRecording[i].position[0] )*grid_width + shift_width)*mapInfo.resolution + mapInfo.origin_y
        moveDir=pathRecording[i].dir
        theta=dirvec2theta(moveDir)
        [x,y,z,w]=RPY2Quar(0,0,theta)
        #  print(x,y,z,w)
        current_pose.orientation.x=x
        current_pose.orientation.y=y
        current_pose.orientation.z=z
        current_pose.orientation.w=w

        current_point.header.stamp = rospy.Time.now()
        current_point.header.frame_id = "map"
        current_point.pose=current_pose

        pathPlanList.append(current_point)

    pathToPub = rospy.Publisher("/coverPath",Path,queue_size=15)
    gui_path = Path()
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        gui_path.header.stamp = rospy.Time.now()
        gui_path.header.frame_id = "map"
        gui_path.poses=pathPlanList
        pathToPub.publish(gui_path)
        rate.sleep()