import cv2
import numpy  as np
import d_star
import copy
import pickle 

class gridPoint:
    def __init__(self):
        self.position=0 # 栅格坐标
        self.chargingCost=0 # 该点到最近充电桩的代价
        self.nearestStaitionPos=0 # 最近充电庄位置坐标
        self.charge_path=0
        self.open_list=0
        self.close_list=0
    def calChargingCost(self,targetList,grid_map,cost_cal_mode): # 筛选最近的充电桩位置
        if cost_cal_mode==1: # d*
            dis_list=[]
            path_list=[]
            for i in range(len(targetList)):
                startpoint=[self.position[0],self.position[1]]
                targetpoint=[targetList[i][0],targetList[i][1]]
                grip_map_temp=copy.deepcopy(grid_map)
                open_list = [[targetpoint[0], targetpoint[1], 0, 0, None, None]]  # 将终点置于open列表中列表中分别有x0,y0坐标,h值,父节点X、Y坐标
                close_list = []
                # 障碍物为0 
                close_list_val=4
                open_list_val=3
                new_list_val=255 # 尚未遍历点的标记
                start_point_val=5
                target_point_val=6
                while grip_map_temp[startpoint[0], startpoint[1]] != close_list_val and open_list != []:
                    [open_list, close_list, grip_map_temp] = d_star.first_search(open_list, close_list, grip_map_temp)

                # 首次搜索完成
                first_path = []
                close_list = np.array(close_list)
                xn = startpoint[0]
                yn = startpoint[1]
                while xn != targetpoint[0] or yn != targetpoint[1]:
                    list1 = list(close_list[np.where((close_list[:, 0] == xn) & (close_list[:, 1] == yn))][0])
                    xn = int(list1[4])
                    yn = int(list1[5])
                    first_path.append(list1)

                first_path.append([targetpoint[0], targetpoint[1], 0, 0, None, None])
                cost_min=first_path[0][3]
                dis_list.append(cost_min)
                path_list.append(first_path)
            min_cost = min(dis_list)
            path_index = dis_list.index(min_cost)
            self.chargingCost=min_cost*2/10 # 往返
            self.nearestStaitionPos=targetList[path_index] 
            self.charge_path=path_list[path_index]
            self.open_list=open_list
            self.close_list=close_list
        if cost_cal_mode==0: # 欧式距离 
            dis_list=[]
            for i in range(len(targetList)):
                distance = np.linalg.norm(np.array(targetList[i]) - np.array([self.position[0],self.position[1]]))
                dis_list.append(distance)
            min_cost = min(dis_list)
            tempPos = dis_list.index(min_cost)
            self.chargingCost=min_cost*2 # 往返
            self.nearestStaitionPos=targetList[tempPos] 

class sprinklerRobot:
    def __init__(self):
        self.full_power=100
        self.remaining_power=100 # 机器人电量
        self.position_now=0 # 画图用
        self.position_next=0 # 画图用
        self.position_last=0
    def charge(self):
        self.remaining_power=self.full_power
    def power_update(self):
        self.remaining_power-=0.5

class pathRecordOneStep:
    def __init__(self):
        self.position=0
        self.dir=0

def pgmMapRead(map_path):
    map_init=cv2.imread(map_path, cv2.IMREAD_GRAYSCALE) # 读取灰度图片 [0 205 254]
    # 查看原始栅格灰度地图元素类型 
    # print(map_init.shape) # (384, 384)
    # a, indices = np.unique(map_init, return_counts=True)    # 每个元素在旧列表里各自出现了几次
    # print("原始栅格地图中元素种类",a) # 原始栅格地图中元素种类 [  0 205 254] 
    # print("原始栅格地图中各类元素个数",indices) # 原始栅格地图中各类元素个数 [  1162 135593  10701]
    return map_init

def mapUpscale(up_width,up_height,map_init):
    up_points = (up_width, up_height)
    map_upscale = cv2.resize(map_init, up_points, interpolation= cv2.INTER_NEAREST)
    return map_upscale

def imageRotate(map_input,angle):
    height, width = map_input.shape[:2]
    center = (width/2, height/2)
    rotate_matrix = cv2.getRotationMatrix2D(center=center, angle=angle, scale=1)
    rotated_image = cv2.warpAffine(src=map_upscale, M=rotate_matrix, dsize=(width, height))
    return rotated_image

def binary_Morphology(map_input):
    kernel = np.ones(shape=[3,3],dtype=np.uint8)
    map_dilate = cv2.dilate(binary_image, kernel, iterations=4)
    kernel = np.ones(shape=[4,4],dtype=np.uint8)
    map_erode = cv2.erode(map_dilate,kernel=kernel, iterations=5)  # 腐蚀操作
    return map_dilate,map_erode

def findAccessibleArea(map_input):
    # 轮廓提取
    # 筛选出可行走区域，最大轮廓为外边界，其余均为障碍物
    contours, _ = cv2.findContours(map_input,  cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE) #CHAIN_APPROX_NONE
    '''
    cv2.findContours(image, mode, method[, contours[, hierarchy[, offset ]]])  
    mode：参数表示轮廓的检索模式，有四种（本文介绍的都是新的cv2接口）：
        cv2.RETR_EXTERNAL：表示只检测外轮廓
        cv2.RETR_LIST：检测的轮廓不建立等级关系
        cv2.RETR_CCOMP：建立两个等级的轮廓，上面的一层为外边界，里面的一层为内孔的边界信息。如果内孔内还有一个连通物体，这个物体的边界也在顶层。
        cv2.RETR_TREE：建立一个等级树结构的轮廓。
    method：轮廓的近似办法：
        cv2.CHAIN_APPROX_NONE：存储所有的轮廓点，相邻的两个点的像素位置差不超过1，即max（abs（x1-x2），abs（y2-y1））==1
        cv2.CHAIN_APPROX_SIMPLE：压缩水平方向，垂直方向，对角线方向的元素，只保留该方向的终点坐标，例如一个矩形轮廓只需4个点来保存轮廓信息
        cv2.CHAIN_APPROX_TC89_L1，CV_CHAIN_APPROX_TC89_KCOS：使用teh-Chinl chain 近似算法
    '''
    # 展示轮廓
    map_edge_show = np.zeros((up_width, up_height), np.uint8) # 新建三通道彩色图片
    map_edge_show[:,:]=255
    cv2.drawContours(map_edge_show, contours, -1, 0, 2)   # 宽度-1是填充模式 
    # cv2.drawContours(map_edge, [contours[0]], -1, 0, -1)   # 宽度-1是填充模式 
    '''
    cv2.drawContours(image, contours, contourIdx, color[, thickness[, lineType[, hierarchy[, maxLevel[, offset ]]]]])  
    image：指明在哪幅图像上绘制轮廓；
    contours：轮廓本身，在Python中是一个list。
    contourIdx：指定绘制轮廓list中的哪条轮廓，如果是-1，则绘制其中的所有轮廓。
    thickness：表明轮廓线的宽度，如果是-1（cv2.FILLED），则为填充模式。
    '''
    # 可通行区域筛选
    # 选择最大轮廓为地图外边界（白色填充），内部小轮廓为障碍物（黑色填充）
    max_contour = max(contours, key=cv2.contourArea)
    map_plan = np.zeros((up_width, up_height), np.uint8) # 新建三通道彩色图片
    cv2.drawContours(map_plan, [max_contour], -1, 255, -1)  # 最大轮廓使用白色填充
    for contour in contours:
        if contour is not max_contour:
            cv2.drawContours(map_plan, [contour], -1, 0, thickness=cv2.FILLED)
    return map_edge_show,map_plan

def createGridMap(map_width,map_height,grid_width,grid_hieght,E_val,map_input,chargeStation,reCalCost):
    num_rows = map_height // grid_hieght # 向下取整
    num_cols = map_width // grid_width
    grid_map = np.zeros((num_rows, num_cols), dtype=np.uint8) # 创建一个空的二维栅格地图
    for row in range(num_rows): # 分别计算每个栅格的平均灰度值
        for col in range(num_cols):
            grid = map_input[row * grid_hieght:(row + 1) * grid_hieght, col * grid_width:(col + 1) * grid_width]
            # 使用条件索引来查找符合条件的元素
            count_unreachable = np.count_nonzero(grid == 0)
            count_needtopaint = np.count_nonzero(grid == 255)
            if count_unreachable > grid_width * grid_hieght/3:
                grid_map[row, col] = 0
            else:
                grid_map[row, col] = 255

    # 消除毛刺（三面均不可达的可通过点）
    for row in range(1,num_rows-1): # 分别计算每个栅格的平均灰度值
        for col in range(1,num_cols-1):
            # (grid_map[row-1, col-1]+grid_map[row-1, col]+grid_map[row-1, col+1]+grid_map[row, col-1]+grid_map[row, col]+grid_map[row, col+1]+grid_map[row+1, col-1]+grid_map[row+1, col]+grid_map[row+1, col+1])/255
            if (grid_map[row-1, col]/255 +grid_map[row, col-1]/255 +grid_map[row, col+1]/255 +grid_map[row+1, col]/255 )< 2:
                grid_map[row, col] = 0
    # cv2.imshow("grid_map_filtered", grid_map) 

    # 用于展示的grid_map
    grid_map_show = np.zeros((num_rows*grid_width, num_cols*grid_hieght,3), dtype=np.uint8)
    for row in range(num_rows):
        for col in range(num_cols):
            grid_map_show[row * grid_hieght:(row + 1) * grid_hieght, col * grid_width:(col + 1) * grid_width]=grid_map[row, col]*np.array([1,1,1])
    for row in range(num_rows):
        cv2.line(grid_map_show, (0,row*grid_hieght), (num_cols*grid_hieght,row*grid_hieght), [100,100,100], 1)
    for col in range(num_cols):
        cv2.line(grid_map_show, (col*grid_width,0),(col*grid_width,num_cols*grid_width), [100,100,100], 1)
    
    # grid_map_show[1 * grid_hieght:(1 + 1) * grid_hieght, 5 * grid_width:(5 + 1) * grid_width]=np.array([0,0,255])
    ''' [row,col]
        col0 col1 col2 col3 col4
    row0
    row1
    row2
    row3
    '''

    # 用于计算的栅格地图
    grid_map_cal=np.zeros((num_rows, num_cols))
    points_temp_unreachable = np.column_stack(np.where(grid_map == 0)) # 不可到达点
    gridInfo=[]# 用于存储栅格信息
    for (x, y) in points_temp_unreachable:
        grid_map_cal[x,y]=-E_val # 不可达为0
    points_temp_needtopaint = np.column_stack(np.where(grid_map == 255)) # 未遍历点
    for (x, y) in points_temp_needtopaint:
        grid_map_cal[x,y]=E_val
    if reCalCost==1:
        for (x, y) in points_temp_needtopaint:
            grid_temp=gridPoint()
            grid_temp.position=np.array([x, y])
            grid_temp.calChargingCost(chargeStation,grid_map,cost_cal_mode)
            gridInfo.append(grid_temp)
        with open('gridInfo.pickle', 'wb') as file:
            pickle.dump(gridInfo, file)
    else:
        with open('gridInfo.pickle', 'rb') as file2:
            gridInfo = pickle.load(file2)

    return grid_map,points_temp_needtopaint,gridInfo,grid_map_show,grid_map_cal

def chooseStartPoint(points_temp_needtopaint,gridInfo):
    # 选择起始点 左上角
    startpoint=0
    x_min = min(points_temp_needtopaint[:,0])
    print("横坐标最小值为：",x_min)
    points_x_min=[]
    for (x, y) in points_temp_needtopaint:
        if x==x_min:
            points_x_min.append([x,y])
    points_x_min = np.array(points_x_min)
    # print(points_x_min)
    y_max = min(points_x_min[:,1])
    for (x, y) in points_x_min:
        if y==y_max:
            startpoint=[x,y]
    print(startpoint)
    return gridInfo,startpoint

def selectNextPos(grid_map_cal,position_now,matrix_correct,E_val):
    # 原始栅格值
    grid_near_val=np.array([[grid_map_cal[position_now[0]-1,position_now[1]-1],grid_map_cal[position_now[0]-1,position_now[1]],grid_map_cal[position_now[0]-1,position_now[1]+1]],
                [grid_map_cal[position_now[0],position_now[1]-1],grid_map_cal[position_now[0],position_now[1]],grid_map_cal[position_now[0],position_now[1]+1]],
                [grid_map_cal[position_now[0]+1,position_now[1]-1],grid_map_cal[position_now[0]+1,position_now[1]],grid_map_cal[position_now[0]+1,position_now[1]+1]]])
    # print("当前点附近的栅格值:",grid_near_val)
    grid_near_val_cal=grid_near_val+matrix_correct # 活性修正后
    # print("当前点附近的栅格活性修正后值:",grid_near_val_cal)
    E_max = grid_near_val_cal.max()
    if E_max<E_val:
        grid_map_cal[position_now[0],position_now[1]]=0
        return 1,0,0 # 1表示进入死路
    # print(E_max)
    target_best=np.column_stack(np.where(grid_near_val_cal == E_max))
    target_best=target_best[0].reshape(2)
    # print(target_best)
    position_next=[position_now[0]+target_best[0]-1,position_now[1]+target_best[1]-1]
    print("position_next",position_next)
    return 0,position_next,(target_best-1).tolist()

# 绘制箭头
def drawArrow(start_point,theta,imageInput):
    arrow_length = grid_width*2
    arrow_color = (204, 51, 255)  # BGR格式，这里是绿色
    arrow_thickness = (int)(grid_width/5)
    end_point = (start_point[0]+(int)(arrow_length*np.cos(theta)), start_point[1]+(int)(arrow_length*np.sin(theta)))
    iamgeOutput = imageInput.copy()
    cv2.arrowedLine(iamgeOutput, start_point, end_point, arrow_color, arrow_thickness)
    return iamgeOutput

def dirvec2theta(dir): 
    base=np.array([0,1])                                   #向量a                             #向量b
    cost=np.dot(base,dir)/(np.linalg.norm(base)*np.linalg.norm(dir))
    theta=np.arccos(cost)
    if dir[0]<0:
        theta=2*np.pi-theta
    print("theta:",theta)
    return theta

def pathPointAppend(path,position,dir):
    pathRecordOneStep_temp=pathRecordOneStep()
    pathRecordOneStep_temp.position=position #初始位置坐标
    pathRecordOneStep_temp.dir=dir # 初始方向
    path.append(pathRecordOneStep_temp)
    return path

if __name__ == '__main__':
    # 参数设置
    chargeStation=[[36,46],[55,78],[53,46],[71,62]] # 充电庄在外边缘
    # chargeStation=[[41,60],[52,72],[58, 62],[49, 52]] # 充电庄在内边缘
    # chargeStation=[[36,46]] # 充电庄位置坐标
    grid_width = 10  # 定义每个栅格的大小，根据需要调整
    grid_hieght = 10
    # map_path="map/HRI_lab.pgm" # 原始pgm格式地图路径
    map_path="map/room.pgm" # 原始pgm格式地图路径
    robot=sprinklerRobot()
    cost_cal_mode=0 # 1 D* 0 欧式距离
    reCalCost=0
    show_arrow=1
    show_time_ms=0
    
    # 原始地图读取
    map_init=pgmMapRead(map_path)
    cv2.imshow("map_init",map_init)
    
    # 将原始栅格地图放大
    up_width = map_init.shape[0]*3
    up_height = map_init.shape[1]*3
    # up_width = (int)(map_init.shape[0]*0.5)
    # up_height = (int)(map_init.shape[1]*0.5)
    map_upscale=mapUpscale(up_width,up_height,map_init)
    cv2.imshow("map_upscale",map_upscale) 

    # 图像旋转
    # angle=0.8
    # rotated_image=imageRotate(map_upscale,angle)
    # cv2.imshow("dst_rot",rotated_image)

    # 图像二值化
    _, binary_image = cv2.threshold(map_upscale, 205, 255, cv2.THRESH_BINARY) # THRESH_BINARY_INV 原始图像边界 0 可行走 254 位置205
    cv2.imshow('Binary Image', binary_image)

    # 形态学操作
    map_dilate,map_erode = binary_Morphology(binary_image)
    cv2.imshow("depth_map_dilate", map_dilate)
    cv2.imshow("depth_map_erode", map_erode)

    # 可通行区域筛选
    map_edge_show,map_plan=findAccessibleArea(map_erode) # map_edge_show仅用于轮廓展示
    cv2.imshow("map_edge_show", map_edge_show)
    cv2.imshow("map_plan", map_plan)
    
    # 栅格地图构建
    map_width = up_width
    map_height = up_height
    E_val=100 
    grid_map,points_temp_needtopaint,gridInfo,grid_map_show,grid_map_cal=createGridMap(map_width,map_height,grid_width,grid_hieght,E_val,map_plan,chargeStation,reCalCost)
    np.save("grid_map_show.npy",grid_map_show)
    np.save("grid_map.npy",grid_map)
    for i in range(len(chargeStation)): # 绘制充电桩
        grid_map_show[chargeStation[i][0] * grid_hieght:(chargeStation[i][0] + 1) * grid_hieght, chargeStation[i][1] * grid_width:(chargeStation[i][1] + 1) * grid_width]=np.array([128,128,255])
    cv2.imshow("grid_map_show", grid_map_show)
    cv2.imshow("grid_map", grid_map) 

    # 机器人运动初始位置确定 
    gridInfo,startpoint=chooseStartPoint(points_temp_needtopaint,gridInfo)
    cv2.imshow("Image_rgb_edge", grid_map_show) 
    print("startpoint:",startpoint) # [36, 46]

    # 路径规划初始化
    # 修正量矩阵
    # 优先横着走
    # matrix_correct=np.array([[0,30,0],
    #                          [70,0,90],
    #                          [0,50,0]])
    # 优先竖着走
    # matrix_correct=np.array([[0,70,0],
    #                          [30,0,50],
    #                          [0,90,0]])
    # matrix_correct=np.array([[0,30,0],
    #                          [70,0,90],
    #                          [0,50,0]])
    # matrix_correct=np.array([[30,0,70],
    #                          [0,0,0],
    #                          [90,0,50]])
    matrix_correct=np.array([[0 ,96, 0],
                             [70,0 ,90],
                             [0 ,50, 0]])
    robot.position_last=startpoint
    robot.position_now=startpoint
    dir_last=[-1,0] # 用于记录运动方向 第一个随便给即可
    grid_map_cal[robot.position_now[0],robot.position_now[1]]=0 # 0表示已经完成洒水

    pathRecording=[] # 用于记录运动路径
    pathRecording=pathPointAppend(pathRecording,startpoint,dir_last) # 记录初始轨迹
    
    # pathRecording.append(startpoint)

    point_wait_to_paint=np.column_stack(np.where(grid_map_cal == E_val))
    print("待洒水点数：",np.shape(point_wait_to_paint)[0])

    # 绘制路径颜色设置
    commonPath=[0,255,0] # 普通路径
    escapePath=[0,0,255]
    while(1):
        while(1):
            # 画图滞后路径计算一个时间单位，因为画图时需要绘制前往下一个栅格方向的箭头
            impasse,robot.position_next,moveDir=selectNextPos(grid_map_cal,robot.position_now,matrix_correct,E_val) # 获取下一个目标栅格坐标/方向
            print(moveDir)
            if impasse==1: # 进入死路
                break
            robot.power_update() # 电量更新
            
            # 画图
            # 直线从now指向next
            if dir_last!=moveDir:
                grid_map_show_arrow=drawArrow((robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),dirvec2theta(moveDir),grid_map_show)
                cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
                cv2.waitKey(show_time_ms)
                pathRecording=pathPointAppend(pathRecording,robot.position_now,moveDir) # 记录轨迹 原地转向

            cv2.line(grid_map_show, (robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),
                    (robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)), commonPath, 3)
            if show_arrow==1: # 箭头指向上一位置（now）到当前位置（next）方向
                grid_map_show_arrow=drawArrow((robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)),dirvec2theta(moveDir),grid_map_show)
                cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
            else:
                cv2.imshow("Image_rgb_edge", grid_map_show)
            cv2.waitKey(show_time_ms)
            pathRecording=pathPointAppend(pathRecording,robot.position_next,moveDir) # 记录轨迹 原地转向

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
                                    grid_map_show_arrow=drawArrow((robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),dirvec2theta(moveDir),grid_map_show)
                                    cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
                                    cv2.waitKey(show_time_ms)
                                    pathRecording=pathPointAppend(pathRecording,robot.position_now,moveDir) # 记录轨迹 原地转向

                                # 绘制路线
                                cv2.line(grid_map_show, (robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),  
                                        (robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)), [255,0,0], 3)
                                if show_arrow==1:
                                        grid_map_show_arrow=drawArrow((robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)),dirvec2theta(moveDir),grid_map_show)
                                        cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
                                else:
                                    cv2.imshow("Image_rgb_edge", grid_map_show)
                                cv2.waitKey(show_time_ms)
                                pathRecording=pathPointAppend(pathRecording,robot.position_next,moveDir) # 记录轨迹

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
                                    grid_map_show_arrow=drawArrow((robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),dirvec2theta(moveDir),grid_map_show)
                                    cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
                                    cv2.waitKey(show_time_ms)
                                    pathRecording=pathPointAppend(pathRecording,robot.position_now,moveDir) # 记录轨迹 原地转向

                                # 绘制路线
                                cv2.line(grid_map_show, (robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),  
                                        (robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)), [110,60,170], 3)
                                if show_arrow==1:
                                        grid_map_show_arrow=drawArrow((robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)),dirvec2theta(moveDir),grid_map_show)
                                        cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
                                else:
                                    cv2.imshow("Image_rgb_edge", grid_map_show)
                                cv2.waitKey(show_time_ms)
                                pathRecording=pathPointAppend(pathRecording,robot.position_next,moveDir) # 记录轨迹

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
                grid_map_show_arrow=drawArrow((robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),dirvec2theta(moveDir),grid_map_show)
                cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
                cv2.waitKey(show_time_ms)
                pathRecording=pathPointAppend(pathRecording,robot.position_now,moveDir) # 记录轨迹

            # 绘制逃逸路线
            cv2.line(grid_map_show, (robot.position_now[1] * grid_hieght+int(grid_hieght/2),robot.position_now[0] * grid_width+int(grid_width/2)),  
                    (robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)), escapePath, 3)
            if show_arrow==1:
                    grid_map_show_arrow=drawArrow((robot.position_next[1] * grid_hieght+int(grid_hieght/2),robot.position_next[0] * grid_width+int(grid_width/2)),dirvec2theta(moveDir),grid_map_show)
                    cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
            else:
                cv2.imshow("Image_rgb_edge", grid_map_show)
            cv2.waitKey(show_time_ms)
            pathRecording=pathPointAppend(pathRecording,robot.position_next,moveDir) # 记录轨迹

            robot.position_last=robot.position_now # 更新用于作图的值
            robot.position_now=robot.position_next # 更新用于作图的值
            grid_map_cal[robot.position_now[0],robot.position_now[1]]=0
            dir_last=moveDir
            
        else:
            print("路径规划完成")
            break
    with open('pathRecording.pickle', 'wb') as file:
            pickle.dump(pathRecording, file)
    # pathRecording = np.array(pathRecording)
    # print(pathRecording.shape)
    # np.save("pathRecording.npy",pathRecording)