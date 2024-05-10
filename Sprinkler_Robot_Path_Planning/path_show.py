import cv2
import numpy  as np
import pickle 

class pathRecordOneStep:
    def __init__(self):
        self.position=0
        self.dir=0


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

grid_width = 10  # 定义每个栅格的大小，根据需要调整
grid_hieght = 10
show_arrow=1

with open('pathRecording.pickle', 'rb') as file2:
    pathRecording = pickle.load(file2)

grid_map_show=np.load("grid_map_show.npy")
# pathRecording=np.load("pathRecording.npy")
cv2.imshow("Image_rgb_edge", grid_map_show) 
cv2.waitKey(0)

position_now=pathRecording[0].position
moveDir=pathRecording[0].dir

for i in range(1,len(pathRecording)):
    position_next=pathRecording[i].position
    moveDir=pathRecording[i].dir

    cv2.line(grid_map_show, (position_now[1] * grid_hieght+int(grid_hieght/2),position_now[0] * grid_width+int(grid_width/2)),
                        (position_next[1] * grid_hieght+int(grid_hieght/2),position_next[0] * grid_width+int(grid_width/2)), [0,255,0], 3)
    if show_arrow==1: # 箭头指向上一位置（now）到当前位置（next）方向
        grid_map_show_arrow=drawArrow((position_next[1] * grid_hieght+int(grid_hieght/2),position_next[0] * grid_width+int(grid_width/2)),dirvec2theta(moveDir),grid_map_show)
        cv2.imshow("Image_rgb_edge", grid_map_show_arrow)
    else:
        cv2.imshow("Image_rgb_edge", grid_map_show)
    cv2.waitKey(0)
    position_now=position_next
