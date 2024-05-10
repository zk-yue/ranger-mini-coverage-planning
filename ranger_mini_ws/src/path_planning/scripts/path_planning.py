import rospy
import numpy as np
import copy
import cv2
from nav_msgs.msg import OccupancyGrid
from collections import Counter
import pickle

import os
import sys

path = os.path.abspath(".")#获取该项目的绝对路径
print(path+"/src/path_planning/scripts")
sys.path.insert(0,path+"/src/path_planning/scripts")#加入文件搜索路径，0的优先级最高
import full_coverage_path_planning

class CostMap(object):
    def __init__(self):
        """
        Constructor for Global Cost map class.
        :param configs: configurations for costmap
        :type configs: OccupancyGrid
        """
        rospy.init_node("path_planning_node")
        self.occupancygrid_msg = None
        self.map_data = None
        self.width = None
        self.height = None
        self.size=None
        self.resolution=None
        costmap_topic = "/move_base/global_costmap/costmap"
        rospy.Subscriber(costmap_topic, OccupancyGrid, self.get_cost_map)

    def get_cost_map(self, msg):
        """
        costmap subscriber's callback function.
        """
        self.occupancygrid_msg = msg
        self.map_data = msg.data
        self.width = msg.info.width
        self.height = msg.info.height
        self.resolution=msg.info.resolution
        print("width:",self.width)
        print("height:",self.height)
        print("resolution:",self.resolution)
        
    def get_map(self):
        """
        This function returns the size and 2D costmap.
        :rtype: [int, int], np.ndarray
        """
        while(not self.occupancygrid_msg):
            continue
        width = copy.deepcopy(self.width)
        height = copy.deepcopy(self.height)
        size = [width, height]
        costmap = copy.deepcopy(self.map_data)
        row, col = size[1], size[0]  # 一维转二维，注意对应关系
        costmap = np.array(costmap)
        
        count_dict = Counter(costmap)
        # 打印每种数字和其个数
        for number, count in count_dict.items():
            print(f"数字 {number} 出现的次数：{count}")
        costmap = costmap.reshape((row, col))
        return size, costmap


def draw_map(map_size, costmap):
    """
        This function returns the RGB image perceived by the camera.
        :rtype: np.ndarray or None
    """
    row, col = map_size[1], map_size[0]  # 一维转二维，注意对应关系
    img = np.zeros((row, col, 3))
    for i in range(row):
        for j in range(col):
        	# 判断无障碍点、未知点和障碍点 画不同颜色
            if costmap[i][j] == 0:
                img[i][j] = [255, 255, 255]
            elif costmap[i][j] == -1:
                img[i][j] = [255, 0, 0]
            elif costmap[i][j] == 99:
                img[i][j] = [255, 255, 0]
            else:
                img[i][j] = [0, 0, 0]
    cv2.imshow('map',img)
    cv2.waitKey(0)
    return img

def filter(map_rgb, costmap): 
    '''
    此函数将建图过程中被可到达区域包围的=的未知区域填充为可到达区域
    使用rgb图像筛选，后对应到costmap中
    '''
    lower_bound = np.array([255, 255, 255], dtype=np.uint8)
    upper_bound = np.array([255, 255, 255], dtype=np.uint8)
    mask = cv2.inRange(map_rgb, lower_bound, upper_bound) # 筛选出可到达区域的掩膜
    cv2.imshow('mask_white',mask)

    print(mask.shape)
    print(np.max(mask))
 
    contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    print(len(contours))
    contour_show = map_rgb.copy()
    for contour in contours:
        cv2.drawContours(contour_show, contour , -1, (0, 0, 255), 1)
        cv2.imshow('area',contour_show)
    for contour in contours:
        mask = np.zeros_like(mask)  # 创建与灰度图像相同大小的黑色掩码
        cv2.drawContours(mask, [contour], -1, 255, thickness=cv2.FILLED)  # 将轮廓绘制在掩码上，填充轮廓内部
        cv2.imshow('mask',mask)
        # cv2.waitKey(0)
        points_masked = np.column_stack(np.where(mask == 255))
        mask_point_total=len(points_masked)
        undetected_cnt=0
        print(len(contour))
        for (x, y) in points_masked:
            if costmap[x][y] == -1:
                undetected_cnt+=1
        if mask_point_total==undetected_cnt+len(contour):
            print('find it')
            for (x, y) in points_masked:
                costmap[x][y] = 0
        else :
            print('not find it')
            print(mask_point_total)
            print(undetected_cnt)

    return costmap

# def findAccessibleArea(map_input):
#     '''
#     从rgb图像中查找可通行区域
#     '''
#     lower_bound = np.array([255, 255, 255], dtype=np.uint8)
#     upper_bound = np.array([255, 255, 255], dtype=np.uint8)
#     mask = cv2.inRange(map_input, lower_bound, upper_bound) # 筛选出可到达区域的掩膜
#     cv2.imshow('AccessibleArea',mask)
#     cv2.waitKey(0)
#     print(np.shape(mask))
#     return mask

if __name__ == "__main__":
    # 参数设置
    # chargeStation=[[5,5],[9,9],[30,30]] # 8*8 充电庄在外边缘
    # chargeStation=[[3,20],[16,3],[31,18],[19,30]] # 9*9 充电庄在外边缘 
    chargeStation=[[2,14],[12,2],[13,20],[21,12]] # 9*9 充电庄在外边缘 
    # chargeStation=[[41,60],[52,72],[58, 62],[49, 52]] # 充电庄在内边缘
    # chargeStation=[[36,46]] # 充电庄位置坐标
    grid_width = 13  # 定义每个栅格的大小，根据需要调整 每个像素0.05米 各个像素对应的栅格大小为0.4*0.4米
    grid_hieght = 13
    robot=full_coverage_path_planning.sprinklerRobot()
    cost_cal_mode=1 # 1 D* 0 欧式距离
    reCalCost=0 # 1 重新计算 0 不重新计算
    show_arrow=1
    show_time_ms=0
    print('Start')
    costmap = CostMap()
    need_press_to_continue = True
    seve_all_points = False
    save_flag=True # 用于控制是否保存转向完成后的第一个点
    
    print('Load...')
    map_size, costmap = costmap.get_map()
    print(map_size)
	
    img=draw_map(map_size, costmap)
    print('绘制原始地图完成!')

    costmap=filter(img, costmap)
    print('滤除未探测到区域完成!')

    img=draw_map(map_size, costmap)
    print('绘制滤波后地图完成!')

    map_plan = full_coverage_path_planning.findAccessibleArea(img)

    # 栅格地图构建
    map_width = map_size[0]
    map_height = map_size[1]
    E_val=100 
    grid_map,points_temp_needtopaint,gridInfo,grid_map_show,grid_map_cal=full_coverage_path_planning.createGridMap(map_width,map_height,grid_width,grid_hieght,E_val,map_plan,chargeStation,reCalCost,cost_cal_mode)
    np.save("./src/path_planning/scripts/grid_map_show.npy",grid_map_show)
    np.save("./src/path_planning/scripts/grid_map.npy",grid_map)
    for i in range(len(chargeStation)): # 绘制充电桩
        grid_map_show[chargeStation[i][0] * grid_hieght:(chargeStation[i][0] + 1) * grid_hieght, chargeStation[i][1] * grid_width:(chargeStation[i][1] + 1) * grid_width]=np.array([128,128,255])
    cv2.imshow("grid_map_show", grid_map_show)
    cv2.imshow("grid_map", grid_map) 
    cv2.waitKey(0)

    # 机器人运动初始位置确定 
    gridInfo,startpoint=full_coverage_path_planning.chooseStartPoint(points_temp_needtopaint,gridInfo)
    cv2.imshow("Image_rgb_edge", grid_map_show) 
    print("startpoint:",startpoint) # [36, 46]
    cv2.waitKey(0)

    # 路径规划初始化
    # 修正量矩阵
    # 横扫模式
    matrix_correct=np.array([[0 ,96, 0],
                             [70,0 ,90],
                             [0 ,50, 0]]) 

    robot.position_last=startpoint
    robot.position_now=startpoint
    dir_last=[-1,0] # 用于记录运动方向 第一个随便给即可
    grid_map_cal[robot.position_now[0],robot.position_now[1]]=0 # 0表示已经完成洒水

    pathRecording=[] # 用于记录运动路径
    pathRecording=full_coverage_path_planning.pathPointAppend(pathRecording,startpoint,dir_last) # 记录初始轨迹
    
    # pathRecording.append(startpoint)

    point_wait_to_paint=np.column_stack(np.where(grid_map_cal == E_val))
    print("待洒水点数：",np.shape(point_wait_to_paint)[0])

    # 绘制路径颜色设置
    commonPath=[0,255,0] # 普通路径
    escapePath=[0,0,255]
    while(1):
        while(1):
            # 画图滞后路径计算一个时间单位，因为画图时需要绘制前往下一个栅格方向的箭头
            impasse,robot.position_next,moveDir=full_coverage_path_planning.selectNextPos(grid_map_cal,robot.position_now,matrix_correct,E_val) # 获取下一个目标栅格坐标/方向
            print(moveDir)
            if impasse==1: # 进入死路
                break
            robot.power_update() # 电量更新
            
            # 画图
            # 直线从now指向next
            if dir_last!=moveDir:
                grid_map_show_arrow=full_coverage_path_planning.drawArrow((robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),full_coverage_path_planning.dirvec2theta(moveDir),grid_map_show,grid_width)
                cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
                if need_press_to_continue==True:
                    cv2.waitKey(show_time_ms)
                pathRecording=full_coverage_path_planning.pathPointAppend(pathRecording,robot.position_now,moveDir) # 记录轨迹 原地转向
                save_flag=True

            cv2.line(grid_map_show, (robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),
                    (robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)), commonPath, 3)
            if show_arrow==1: # 箭头指向上一位置（now）到当前位置（next）方向
                grid_map_show_arrow=full_coverage_path_planning.drawArrow((robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)),full_coverage_path_planning.dirvec2theta(moveDir),grid_map_show,grid_width)
                cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
            else:
                cv2.imshow("Image_rgb_edge", grid_map_show)
            if need_press_to_continue==True:
                cv2.waitKey(show_time_ms)
            if seve_all_points==True or save_flag==True:
                pathRecording=full_coverage_path_planning.pathPointAppend(pathRecording,robot.position_next,moveDir) # 记录轨迹 原地转向
                save_flag=False

            robot.position_last=robot.position_now # 更新用于作图的值
            robot.position_now=robot.position_next # 更新用于作图的值
            grid_map_cal[robot.position_now[0],robot.position_now[1]]=0 # 将当前位置标记为已经喷洒
            dir_last=moveDir
            # print("robot.position_last",robot.position_last)
            # print("robot.position_now",robot.position_now)
 
            # 更新gridInfo 并判断是否需要前往充电
            for i, obj in enumerate(gridInfo):
                if obj.position[0] == robot.position_next[0] and obj.position[1] == robot.position_next[1]: # 选择当前位置栅格对象
                    if robot.remaining_power<gridInfo[i].chargingCost:
                        if cost_cal_mode==1:
                            # 去充电
                            for j in range(1,len(gridInfo[i].charge_path)):
                                robot.position_next=[gridInfo[i].charge_path[j][0],gridInfo[i].charge_path[j][1]]
                                moveDir=[robot.position_next[0]-robot.position_now[0],robot.position_next[1]-robot.position_now[1]]
                                # 车头转向逃逸路线方向
                                if dir_last!=moveDir:
                                    grid_map_show_arrow=full_coverage_path_planning.drawArrow((robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),full_coverage_path_planning.dirvec2theta(moveDir),grid_map_show,grid_width)
                                    cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
                                    if need_press_to_continue==True:
                                        cv2.waitKey(show_time_ms)
                                    pathRecording=full_coverage_path_planning.pathPointAppend(pathRecording,robot.position_now,moveDir) # 记录轨迹 原地转向
                                    save_flag=True

                                # 绘制路线
                                cv2.line(grid_map_show, (robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),  
                                        (robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)), [255,0,0], 3)
                                if show_arrow==1:
                                        grid_map_show_arrow=full_coverage_path_planning.drawArrow((robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)),full_coverage_path_planning.dirvec2theta(moveDir),grid_map_show,grid_width)
                                        cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
                                else:
                                    cv2.imshow("Image_rgb_edge", grid_map_show)
                                if need_press_to_continue==True:
                                    cv2.waitKey(show_time_ms)
                                if seve_all_points==True or save_flag==True:
                                    pathRecording=full_coverage_path_planning.pathPointAppend(pathRecording,robot.position_next,moveDir) # 记录轨迹
                                    save_flag=False

                                robot.position_last=robot.position_now # 更新用于作图的值
                                robot.position_now=robot.position_next # 更新用于作图的值
                                dir_last=moveDir

                            # 充电
                            robot.charge() # 充满电

                            # 返回原始位置
                            for j in range(len(gridInfo[i].charge_path)-2,-1,-1):
                                robot.position_next=[gridInfo[i].charge_path[j][0],gridInfo[i].charge_path[j][1]]
                                moveDir=[robot.position_next[0]-robot.position_now[0],robot.position_next[1]-robot.position_now[1]]
                                # 车头转向逃逸路线方向
                                if dir_last!=moveDir:
                                    grid_map_show_arrow=full_coverage_path_planning.drawArrow((robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),full_coverage_path_planning.dirvec2theta(moveDir),grid_map_show,grid_width)
                                    cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
                                    if need_press_to_continue==True:
                                        cv2.waitKey(show_time_ms)
                                    pathRecording=full_coverage_path_planning.pathPointAppend(pathRecording,robot.position_now,moveDir) # 记录轨迹 原地转向
                                    save_flag=True

                                # 绘制路线
                                cv2.line(grid_map_show, (robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),  
                                        (robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)), [110,60,170], 3)
                                if show_arrow==1:
                                        grid_map_show_arrow=full_coverage_path_planning.drawArrow((robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)),full_coverage_path_planning.dirvec2theta(moveDir),grid_map_show,grid_width)
                                        cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
                                else:
                                    cv2.imshow("Image_rgb_edge", grid_map_show)
                                if need_press_to_continue==True:
                                    cv2.waitKey(show_time_ms)
                                if seve_all_points==True or save_flag==True:
                                    pathRecording=full_coverage_path_planning.pathPointAppend(pathRecording,robot.position_next,moveDir) # 记录轨迹
                                    save_flag=False

                                robot.position_last=robot.position_now # 更新用于作图的值
                                robot.position_now=robot.position_next # 更新用于作图的值
                                dir_last=moveDir

                        if cost_cal_mode==0:
                            # 去充电
                            robot.position_next=gridInfo[i].nearestStaitionPos
                            robot.position_last=robot.position_now
                            cv2.line(grid_map_show, (robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),  
                            (robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)), [255,0,0], 3)
                            robot.position_last=robot.position_now
                            robot.position_now=robot.position_next
    
                            cv2.imshow("Image_rgb_edge", grid_map_show)
                            if need_press_to_continue==True:
                                cv2.waitKey(show_time_ms)
                            # 充电
                            robot.charge() # 充满电
                            # 回到中断位置
                            robot.position_next=robot.position_last
                            cv2.line(grid_map_show, (robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),  
                            (robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)), [0,255,255], 3)
                            robot.position_last=robot.position_now
                            robot.position_now=robot.position_next
                            cv2.imshow("Image_rgb_edge", grid_map_show)
                            if need_press_to_continue==True:
                                cv2.waitKey(show_time_ms)
                    break

        point_wait_to_paint=np.column_stack(np.where(grid_map_cal == E_val)) # 待洒水点个数
        # print("最终形状为",np.shape(point_wait_to_paint))

        # 死区逃逸
        dis_list=[]
        if np.shape(point_wait_to_paint)[0]>0: # 待洒水点个数不为0，则指向死去逃逸代码
            for point_wait_to_paint_temp in point_wait_to_paint:
                distance = np.linalg.norm(point_wait_to_paint_temp - robot.position_now)
                dis_list.append(distance)
            # 找到最大元素的值
            max_value = min(dis_list)
            # 找到最大元素的下标
            max_index = dis_list.index(max_value)
            robot.position_next=(point_wait_to_paint[max_index]).tolist()
            moveDir=[robot.position_next[0]-robot.position_now[0],robot.position_next[1]-robot.position_now[1]]

            # 车头转向逃逸路线方向
            if dir_last!=moveDir:
                grid_map_show_arrow=full_coverage_path_planning.drawArrow((robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),full_coverage_path_planning.dirvec2theta(moveDir),grid_map_show,grid_width)
                cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
                if need_press_to_continue==True:
                    cv2.waitKey(show_time_ms)
                pathRecording=full_coverage_path_planning.pathPointAppend(pathRecording,robot.position_now,moveDir) # 记录轨迹

            # 绘制逃逸路线
            cv2.line(grid_map_show, (robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),  
                    (robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)), escapePath, 3)
            if show_arrow==1:
                    grid_map_show_arrow=full_coverage_path_planning.drawArrow((robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)),full_coverage_path_planning.dirvec2theta(moveDir),grid_map_show,grid_width)
                    cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
            else:
                cv2.imshow("Image_rgb_edge", grid_map_show)
            if need_press_to_continue==True:
                cv2.waitKey(show_time_ms)
            pathRecording=full_coverage_path_planning.pathPointAppend(pathRecording,robot.position_next,moveDir) # 记录轨迹
            robot.position_last=robot.position_now # 更新用于作图的值
            robot.position_now=robot.position_next # 更新用于作图的值
            grid_map_cal[robot.position_now[0],robot.position_now[1]]=0
            dir_last=moveDir
        else:
            print("路径规划完成")
            cv2.waitKey(0)
            break
    with open('./src/path_planning/scripts/pathRecording.pickle', 'wb') as file:
            pickle.dump(pathRecording, file)
    # 传递参数
    param={'grid_width':grid_width,'grid_hieght':grid_hieght,"grid_map":grid_map}
    with open('./src/path_planning/scripts/param_transfer.pickle', 'wb') as file1:
            pickle.dump(param, file1)
    
    print(len(pathRecording))