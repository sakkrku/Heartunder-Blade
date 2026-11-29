import image , math , sensor , ustruct , time
import ulab as np
from machine import UART
from fpioa_manager import fm


f_x = (2.8 / 3.984) * 160 # find_apriltags defaults to this if not set
f_y = (2.8 / 2.952) * 120 # find_apriltags defaults to this if not set
c_x = 160 * 0.5 # find_apriltags defaults to this if not set (the image.w * 0.5)
c_y = 120 * 0.5 # find_apriltags defaults to this if not set (the image.h * 0.5)

def uart_init():
    """IO6(TX)->STM32 的 RX, IO7(RX)<-STM32 的 TX, 115200 8N1, 共地"""
    global uart
    fm.register(6, fm.fpioa.UART1_TX, force=True)
    fm.register(7, fm.fpioa.UART1_RX, force=True)
    # ② 开串口：115200，8 数据位、无校验、1 停止位
    uart = UART(UART.UART1, 115200, 8, 0, 1, timeout=20, read_buf_len=256)

FRAME_HEAD = bytes([0xC0, 0xC1])
FRAME_TAIL = 0xC2


_started = False

def degrees(radians):               #弧度转角度
    return (180 * radians) / math.pi

def get_local_info ():                                  #把tag的姿态存在这个函数里面，用拆包提取数据出来
    tag_x_distance = tag.x_translation()
    tag_y_distance = tag.y_translation()
    tag_z_distance = tag.z_translation() 
    tag_x_rotate = tag.x_rotation()
    tag_y_rotate = tag.y_rotation()
    tag_z_rotate = tag.z_rotation()
    return tag_x_distance , tag_y_distance , tag_z_distance , tag_x_rotate , tag_y_rotate , tag_z_rotate

def calculate_distance_rotate (tag_x_distance , tag_y_distance , tag_z_distance , tag_x_rotate ):         #用坐标系计算相机坐标系下目标区域的向量,x轴向右，y轴向下，z轴向前
    camera_tag = np.array([                             #相机到tag的平移矩阵
        [tag_x_distance , 0 , 0 ],
        [0 , tag_y_distance , 0 ],
        [0 , 0 , tag_z_distance ]
    ])

    rotate_camera_tag = np.array([                                                          #相机到tag的旋转矩阵
        [math.cos( math.pi - tag_x_rotate ) , 0 , math.sin( math.pi - tag_x_rotate )],
        [0 , 1 , 0],
        [ -math.sin( math.pi - tag_x_rotate ) , 0 , math.cos( math.pi - tag_x_rotate )]
    ])

    tag_goal = np.array([                           #tag到目标区域的距离
        [ 0 , 0 ,0 ],
        [ 0 , 0 ,0 ],
        [ 0 , 0 ,0.725]
    ])

    camera_tag_rotation = np.dot( rotate_camera_tag , camera_tag)     #相机坐标旋转到tag坐标

    camera_goal = camera_tag_rotation + tag_goal

    return camera_goal

def send_distance_and_rotation (angle , distance):            #串口通信发送信息
    tail = ustruct.pack("<2B", 0xC0, 0xC1)
    sum_tail = sum(tail)
    chk_sum = (sum_tail+sum(float_data)) & 0xFF
    float_data = ustruct.pack("<2f" , angle , distance )
    pkg_16byte = FRAME_HEAD + float_data + bytes([chk_sum, FRAME_TAIL])
    send_frame = pkg_16byte + bytes([status_byte])
    return    uart.write()


def get_start():
    """收到 STM32 发来的 0x01 就是确认启动，收到一次后一直为 True"""
    global _started
    if _started:
        return True
    data = uart.read()          # 非阻塞读，把缓冲区里现有的字节全取出来
    if data and 1 in data:      # 收到的字节里有 0x01
        _started = True
    return _started



def main():
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QQVGA)
    sensor.skip_frames(time=2000)
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)
    clock = time.clock()
    uart_init()

    while(True):
        clock.tick()
        img = sensor.snapshot()
        start = get_start()
        start1 = start[0]
        if start:
            for tag in img.find_apriltags(fx=f_x, fy=f_y, cx=c_x, cy=c_y): # defaults to TAG36H11
                img.draw_rectangle(tag.rect(), color = (255, 0, 0))
                img.draw_cross(tag.cx(), tag.cy(), color = (0, 255, 0))
                tag_x_distance , tag_y_distance , tag_z_distance , tag_x_rotate , tag_y_rotate , tag_z_rotate = get_local_info()
                camera_goal = calculate_distance_rotate(tag_x_distance , tag_y_distance , tag_z_distance , tag_x_rotate )
                X_camera_goal = camera_goal [0] [0][0]
                Z_camera_goal = camera_goal [0] [2][2]
                rotato_camera_goal = math.atan(Z_camera_goal / X_camera_goal)
                distance_camera_goal = math.hypot(X_camera_goal , Z_camera_goal)
                send_distance_and_rotation(rotato_camera_goal , distance_camera_goal)    
