import cv2
import numpy  as np
import pickle

grid_width = 10  # 定义每个栅格的大小，根据需要调整
grid_hieght = 10

pathRecording=np.load("pathRecording.npy")
print(pathRecording.shape)
grid_map_show=np.load("grid_map_show.npy")

def drawArrow(start_point,theta,imageInput):
    arrow_length = grid_width*2
    arrow_color = (0, 255, 0)  # BGR格式，这里是绿色
    arrow_thickness = (int)(grid_width/5)
    end_point = (start_point[0]+(int)(arrow_length*np.cos(theta)), start_point[1]+(int)(arrow_length*np.sin(theta)))
    iamgeOutput = imageInput.copy()
    cv2.arrowedLine(iamgeOutput, start_point, end_point, arrow_color, arrow_thickness)
    return iamgeOutput

def dirvec2theta(dir): 
    base=np.array([1,0])                                   #向量a                             #向量b
    cost=np.dot(base,dir)/(np.linalg.norm(base)*np.linalg.norm(dir))
    theta=np.arccos(cost)
    if dir[1]>0:
        theta=2*np.pi-theta
    print("theta:",theta)
    return theta

# dir=np.array([1,0])
a=np.array([1,0])                                   #向量a
b=np.array([1,0])                                  #向量b
# cost=np.dot(a,b)/(np.linalg.norm(a)*np.linalg.norm(b))
# theta=np.arccos(cost)
# if b[1]>0:
#     theta=2*np.pi-theta
# print(dirvec2theta(dir))

# 设置箭头的起点和终点坐标
start_point = (50, 50)
# # arrowed_image=drawArrow(start_point,0,grid_map_show)
arrowed_image=drawArrow(start_point,np.pi/2,grid_map_show)

cv2.imshow("Image_rgb_edge", arrowed_image) 
cv2.waitKey(0)

# dir=np.array([1,0])
# dir=tuple(dir)
# print(dir)
print(a==b)
print((a==b).all())
c=[1,0]
d=[1,1]
print(c==d)

e=[[1,2],[3,4]]
f=[[1,2],[3,4]]
e.append(f)
print(e)