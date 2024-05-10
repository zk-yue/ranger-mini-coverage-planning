import cv2
import numpy  as np
import matplotlib as plt
import copy
import math

# 将邻域放入open_list中
def open_list_append(x0, y0, x1, y1, h0, h1, map_grid, open_list): # h1 = 10或15
    if map_grid[x1, y1] != 4 and map_grid[x1, y1] != 0:  # 左边没有越界并且没有在closelist里面
        if map_grid[x1, y1] == 3:  # 如果是在open_list中,h要更新
            open_list = np.array(open_list)
            if (h1 + h0) < open_list[np.where((open_list[:, 0] == x1) & (open_list[:, 1] == y1)), 2]:
                h = h1 + h0
                k = h1 + h0
                open_list[np.where((open_list[:, 0] == x1) & (open_list[:, 1] == y1)), 2] = h
                open_list[np.where((open_list[:, 0] == x1) & (open_list[:, 1] == y1)), 3] = k
                open_list[np.where((open_list[:, 0] == x1) & (open_list[:, 1] == y1)), 4] = x0
                open_list[np.where((open_list[:, 0] == x1) & (open_list[:, 1] == y1)), 5] = y0
            open_list = list(open_list.tolist())

        else:  # 是new节点
            h = h1 + h0
            k = h1 + h0
            # open_list = list(open_list)
            open_list.append([x1, y1, h, k, x0, y0])
            map_grid[x1, y1] = 3
    return open_list

# 首次搜索
def first_search(open_list, close_list, map_grid):  # 给出终点坐标，完成首次遍历
    # 采用D算法遍历
    # 选openlist中h最小的,将openlist按照h排序，取第一个，并删除第一个，将它放到close_list里面
    open_list = list(open_list)
    open_list.sort(key=lambda x: x[2]) # 按照每个元素的第三个值升序排列
    # open_list.pop(0)
    insert_list = open_list[0]  # 引入中间列表，用来存储每一次被选中的遍历的点 选中h0最小的点
    x0 = int(insert_list[0])
    y0 = int(insert_list[1])
    open_list.pop(0)
    close_list.append(list(insert_list)) # openlist中弹出的点放入closelist
    map_grid[x0, y0] = 4  # 被加入到close_list里面

    # 找insert_list的邻域 ----->寻找顺序：从左边开始逆时针
    h0 = int(insert_list[2]) # 获取选中点代价，在此基础上计算周围点的代价

    x1 = x0
    y1 = y0 - 1
    h1 = 10
    open_list = open_list_append(x0, y0, x1, y1, h0, h1, map_grid, open_list)

    x1 = x0 - 1
    y1 = y0 - 1
    h1 = 14
    open_list = open_list_append(x0, y0, x1, y1, h0, h1, map_grid, open_list)

    x1 = x0 - 1
    y1 = y0
    h1 = 10
    open_list = open_list_append(x0, y0, x1, y1, h0, h1, map_grid, open_list)

    x1 = x0 - 1
    y1 = y0 + 1
    h1 = 14
    open_list = open_list_append(x0, y0, x1, y1, h0, h1, map_grid, open_list)

    x1 = x0
    y1 = y0 + 1
    h1 = 10
    open_list = open_list_append(x0, y0, x1, y1, h0, h1, map_grid, open_list)

    x1 = x0 + 1
    y1 = y0 + 1
    h1 = 14
    open_list = open_list_append(x0, y0, x1, y1, h0, h1, map_grid, open_list)

    x1 = x0 + 1
    y1 = y0
    h1 = 10
    open_list = open_list_append(x0, y0, x1, y1, h0, h1, map_grid, open_list)

    x1 = x0 + 1
    y1 = y0 - 1
    h1 = 14
    open_list = open_list_append(x0, y0, x1, y1, h0, h1, map_grid, open_list)

    return [open_list, close_list, map_grid]

# 接下来把这个点扩散出去
def find_neighbor(x0, y0, x1, y1, k_old, hx, h1, close_list):
    close_list = np.array(close_list)
    hy = close_list[np.where((close_list[:, 0] == x1) & (close_list[:, 1] == y1)), 2][0]
    if (hy <= k_old) and (hx > hy + h1):
        close_list[np.where((close_list[:, 0] == x0) & (close_list[:, 1] == y0)), 4] = x1
        close_list[np.where((close_list[:, 0] == x0) & (close_list[:, 1] == y0)), 5] = y1
        close_list[np.where((close_list[:, 0] == x0) & (close_list[:, 1] == y0)), 2] = hy + h1
        hx = hy + h1
    return [hx, list(close_list.tolist())]

# 扩散程序 process-state:先弹出openlist列表中k最小的节点，并删除这个节点。然后分类处理：
def process_state(open_list, close_list, map_grid):
    # 修改这个点的h值
    open_list.sort(key=lambda x: x[3])  # 先排序，选择k最小的节点
    X = open_list[0]  # X表示k最小的节点 在路径上
    x0 = int(X[0])
    y0 = int(X[1])
    close_list.append(X)  # 将它放入closelist
    map_grid[x0, y0] = 4
    open_list.remove(X)
    # 从openlist中删除这个节点
    # 分类处理：（该节点处于lower状态，该节点处于lower状态）
    k_old = X[3]
    hx = X[2]
    # print(close_list)

    if k_old < hx:  # k_old是上升状态 hx是inf
        x1 = x0
        y1 = y0 - 1
        h1 = 10
        [hx, close_list] = find_neighbor(x0, y0, x1, y1, k_old, hx, h1, close_list)

        x1 = x0 - 1
        y1 = y0 - 1
        h1 = 14
        [hx, close_list] = find_neighbor(x0, y0, x1, y1, k_old, hx, h1, close_list)

        x1 = x0 - 1
        y1 = y0
        h1 = 10
        [hx, close_list] = find_neighbor(x0, y0, x1, y1, k_old, hx, h1, close_list)

        x1 = x0 - 1
        y1 = y0 + 1
        h1 = 14
        [hx, close_list] = find_neighbor(x0, y0, x1, y1, k_old, hx, h1, close_list)

        x1 = x0
        y1 = y0 + 1
        h1 = 10
        [hx, close_list] = find_neighbor(x0, y0, x1, y1, k_old, hx, h1, close_list)

        x1 = x0 + 1
        y1 = y0 + 1
        h1 = 14
        [hx, close_list] = find_neighbor(x0, y0, x1, y1, k_old, hx, h1, close_list)

        x1 = x0 + 1
        y1 = y0
        h1 = 10
        [hx, close_list] = find_neighbor(x0, y0, x1, y1, k_old, hx, h1, close_list)

        x1 = x0 + 1
        y1 = y0 - 1
        h1 = 14
        [hx, close_list] = find_neighbor(x0, y0, x1, y1, k_old, hx, h1, close_list)
        # 找它的邻节点，看能不能让它的h降低
        #print(hx)

    open_list.sort(key=lambda x: x[3])  # 先排序，选择k最小的节点
    k_min = open_list[0][3]  #
    return [open_list, list(close_list), map_grid,k_min,hx]

if __name__ == '__main__':
    grid_width = 10  # 定义每个栅格的大小，根据需要调整
    grid_hieght = 10
    chargeStation=[[36,46],[55,78],[53,46],[71,62]] # 充电庄位置坐标

    # 加载栅格地图
    grid_map_show=np.load("grid_map_show.npy")
    grid_map=np.load("grid_map.npy")

    # 出发点
    startpoint=[37, 49]
    grid_map_show[startpoint[0] * grid_hieght:(startpoint[0] + 1) * grid_hieght, startpoint[1] * grid_width:(startpoint[1] + 1) * grid_width]=np.array([0,0,255])

    # 目标点
    targetpoint=[58, 57]
    grid_map_show[targetpoint[0] * grid_hieght:(targetpoint[0] + 1) * grid_hieght, targetpoint[1] * grid_width:(targetpoint[1] + 1) * grid_width]=np.array([255,0,255])

    # 绘制充电桩
    for i in range(len(chargeStation)):
        grid_map_show[chargeStation[i][0] * grid_hieght:(chargeStation[i][0] + 1) * grid_hieght, chargeStation[i][1] * grid_width:(chargeStation[i][1] + 1) * grid_width]=np.array([128,128,255])
    cv2.imshow("grid_map_show", grid_map_show) 
    cv2.waitKey(0)

    open_list = [[targetpoint[0], targetpoint[1], 0, 0, None, None]]  # 将终点置于open列表中列表中分别有x0,y0坐标,h值,父节点X、Y坐标
    close_list = []

    grip_map_temp=copy.deepcopy(grid_map)

    # 障碍物为0
    close_list_val=4
    open_list_val=3
    new_list_val=255 # 尚未遍历点的标记
    start_point_val=5
    target_point_val=6
    while grip_map_temp[startpoint[0], startpoint[1]] != close_list_val and open_list != []:
        [open_list, close_list, grip_map_temp] = first_search(open_list, close_list, grip_map_temp)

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
    print(len(first_path))
    # draw_effect(grip_map_temp,first_path)
    position_now=[startpoint[0],startpoint[1]]

    for i in range(1,len(first_path)):
        position_next=[first_path[i][0],first_path[i][1]]
        cv2.line(grid_map_show, (position_now[1] * grid_hieght+int(grid_hieght/2),position_now[0] * grid_width+int(grid_width/2)),  
                        (position_next[1] * grid_hieght+int(grid_hieght/2),position_next[0] * grid_width+int(grid_width/2)), [0,255,0], 3)
        position_now=position_next
        print(position_next)
        cv2.imshow("Image_rgb_edge", grid_map_show) 
        cv2.waitKey(0)

    cost_min=close_list[np.where((close_list[:, 0] == startpoint[0]) & (close_list[:, 1] == startpoint[1]))][0][3]
    print(cost_min)
    cost_min=first_path[0][3]
    print(cost_min)


    obstacle = [(45,52), (49,52),(58,54),[39, 51]]
    for i in range(len(obstacle)):
        grid_map_show[obstacle[i][0] * grid_hieght:(obstacle[i][0] + 1) * grid_hieght, obstacle[i][1] * grid_width:(obstacle[i][1] + 1) * grid_width]=np.array([0,0,0])


    for i in range(len(obstacle)):
        if i>0:
            close_list=np.array(close_list)
        grip_map_temp[obstacle[i][0], obstacle[i][1]] = 0
        close_list[np.where((close_list[:, 4] == obstacle[i][0]) & (close_list[:, 5] == obstacle[i][1])), 2] = math.inf # 新增障碍物的所有子节点全部变为inf
        print(np.where((close_list[:, 4] == obstacle[i][0]) & (close_list[:, 5] == obstacle[i][1])))
        close_list[np.where((close_list[:, 0] == obstacle[i][0]) & (close_list[:, 1] == obstacle[i][1])), 2] = math.inf # 新增障碍物变为inf
        print(np.where((close_list[:, 0] == obstacle[i][0]) & (close_list[:, 1] == obstacle[i][1])))
        insertRow = list(close_list[np.where((close_list[:, 4] == obstacle[i][0]) & (close_list[:, 5] == obstacle[i][1]))][0]) # 选择出子节点中k最小的（在原始路径上的子节点）
        print(close_list[np.where((close_list[:, 4] == obstacle[i][0]) & (close_list[:, 5] == obstacle[i][1]))])
        x = int(insertRow[0])
        y = int(insertRow[1])
        open_list.append(insertRow)  # ->>>>>>open_list是列表格式
        grip_map_temp[x, y] = 3 # 开启列表
        close_list = list(close_list.tolist())  # ----->>>>>close_list是列表格式
        close_list.remove(insertRow)
        open_list.sort(key=lambda x: x[3])  # 先排序，选择k最小的节点
        k_min = open_list[0][3]  #
        hx = open_list[0][2]

        while k_min<hx:
            [open_list, close_list, grip_map_temp,k_min,hx] = process_state(open_list, close_list, grip_map_temp)

    # 避障
    second_path = []
    close_list = np.array(close_list)
    xn = startpoint[0]
    yn = startpoint[1]
    while xn != targetpoint[0] or yn != targetpoint[1]:
        list1 = list(close_list[np.where((close_list[:, 0] == xn) & (close_list[:, 1] == yn))][0])
        xn = int(list1[4])
        yn = int(list1[5])
        second_path.append(list1)

    second_path.append([targetpoint[0], targetpoint[1], 0, 0, None, None])
    print("Find it")
    position_now=[startpoint[0],startpoint[1]]

    for i in range(1,len(second_path)):
        position_next=[second_path[i][0],second_path[i][1]]
        cv2.line(grid_map_show, (position_now[1] * grid_hieght+int(grid_hieght/2),position_now[0] * grid_width+int(grid_width/2)),  
                        (position_next[1] * grid_hieght+int(grid_hieght/2),position_next[0] * grid_width+int(grid_width/2)), [0,0,225], 3)
        position_now=position_next
        print(position_next)
        cv2.imshow("Image_rgb_edge", grid_map_show) 
        cv2.waitKey(0)

    # pathRecording=np.load("pathRecording.npy")
    # print(pathRecording.shape)
    # position_now=pathRecording[0]
    # print(position_now)
    # for i in range(1,pathRecording.shape[0]):
    #     position_next=pathRecording[i]
    #     cv2.line(grid_map_show, (position_now[1] * grid_hieght+int(grid_hieght/2),position_now[0] * grid_width+int(grid_width/2)),  
    #                     (position_next[1] * grid_hieght+int(grid_hieght/2),position_next[0] * grid_width+int(grid_width/2)), [0,255,0], 3)
    #     position_now=position_next
    #     cv2.imshow("Image_rgb_edge", grid_map_show) 
    #     cv2.waitKey(0)

