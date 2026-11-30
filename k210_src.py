import image , math , sensor , ustruct , time
import ulab as np
from machine import UART
from fpioa_manager import fm


f_x = (2.8 / 3.984) * 160 # find_apriltags defaults to this if not set
f_y = (2.8 / 2.952) * 120 # find_apriltags defaults to this if not set
c_x = 160 * 0.5 # find_apriltags defaults to this if not set (the image.w * 0.5)
c_y = 120 * 0.5 # find_apriltags defaults to this if not set (the image.h * 0.5)

#---------------------------------初始化传感器------------------------------------------------------

def initlize():
    sensor.reset()
    sensor.set_pixformat(sensor.GRAYSCALE)
    sensor.set_framesize(sensor.QQVGA)
    sensor.skip_frames(time=2000)
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)



#----------------------------------角度和位移的计算-------------------------------------------------

def degrees(radians):               #弧度转角度
    return (180 * radians) / math.pi

def get_local_info (tag):                                  #把tag的姿态存在这个函数里面，用拆包提取数据出来
    tag_x_distance = tag.x_translation()
    tag_y_distance = tag.y_translation()
    tag_z_distance = tag.z_translation() 
    tag_x_rotate = tag.x_rotation()


    return tag_x_distance , tag_y_distance , tag_z_distance , tag_x_rotate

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


#------------------------------通信----------------------------------------------------------
CRC16_INIT = 0xFFFF
FRAME_HEAD = bytes( [ 0xC0, 0xC1 ] )
_rx_buf = bytearray()
# 启动帧的数据区：两个 0x01
START_DATA = bytes( [ 0x01, 0x01 ] )
# 2(头) + 2(数据) + 2(CRC) + 1(尾) = 7
START_FRAME_LEN = len( FRAME_HEAD ) + len( START_DATA ) + 2 

def uart_init():
    """IO6(TX)->STM32 的 RX, IO7(RX)<-STM32 的 TX, 115200 8N1, 共地"""
    global uart
    fm.register(6, fm.fpioa.UART1_TX, force=True)
    fm.register(7, fm.fpioa.UART1_RX, force=True)
    # ② 开串口：115200，8 数据位、无校验、1 停止位
    uart = UART(UART.UART1, 115200, 8, 0, 1, timeout=20, read_buf_len=256)

def crc13( data, crc=CRC16_INIT ):
    for byte in data:
        crc ^= ( byte & 0xFF ) << 8
        for _ in range( 8 ):
            if crc & 0x8000:
                crc = ( ( crc << 1 ) ^ 0x1021 ) & 0xFFFF
            else:
                crc = ( crc << 1 ) & 0xFFFF
    return crc


def send_distance_and_rotation (angle , distance):            #串口通信发送信息
    
    float_data = ustruct.pack("<2f" , angle , distance )
    crc_data = FRAME_HEAD + float_data
    crc = crc13( crc_data )
    pkg_13byte = FRAME_HEAD + float_data +  ustruct.pack( "<H", crc )


    return    uart.write( pkg_13byte )



def get_start():
    #等 STM32 发来的启动帧：C0 C1 01 01 <crc_lo> <crc_hi> C2。
    #只认「帧头 + 两个 0x01 + CRC 正确 + 帧尾正确」这一种组合，
    #收到一次后 _started 永久为 True，不再重复解析。
    #为什么不能像原来那样 `if 1 in data` 就认定启动：
    #上行数据帧里的 float 字节随时可能出现 0x01，甚至上电时串口线上的
    #噪声里也会有 0x01，靠「收到过 1」判断等于没有校验，很容易误启动。
    #现在帧头、数据、CRC、帧尾四道检查都过了才算数。

    global _started
    if _started:
        return True
    # 把缓冲区里现有的字节全部取出来追加到 _rx_buf
    chunk = uart.read()
    if chunk:
        _rx_buf.extend( chunk )
    while True:
        # ---- 1. 找帧头 ----
        head_at = _rx_buf.find( FRAME_HEAD )
        if head_at < 0:
            # 整段都没有帧头。但最后一个字节可能是下一个帧头的前半截（0xC0），
            # 要留着，否则拆包时会把它丢掉，导致永远对不上。
            keep = 1 if ( len( _rx_buf ) > 0 and _rx_buf[-1] == FRAME_HEAD[0] ) else 0
            drop = len( _rx_buf ) - keep
            if drop > 0:
                del _rx_buf[:drop]
            return False
        # 帧头前面有垃圾，砍掉
        if head_at > 0:
            del _rx_buf[:head_at]
        # ---- 2. 帧还没收全，等下一次调用 ----
        if len( _rx_buf ) < START_FRAME_LEN:
            return False
        frame = _rx_buf[:START_FRAME_LEN]
        # ---- 4. 数据区必须是 0x01 0x01 ----
        if frame[2] != START_DATA[0] or frame[3] != START_DATA[1]:
            del _rx_buf[:1]
            continue
        # ---- 5. CRC：覆盖前 4 字节（帧头 + 数据区） ----
        crc_recv = frame[4] | ( frame[5] << 8 )      # 小端还原
        if crc13( frame[:4] ) != crc_recv:
            del _rx_buf[:1]
            continue
        # ---- 6. 全部通过 ----
        del _rx_buf[:START_FRAME_LEN]
        del _rx_buf[:]               # 启动帧只认一次，剩下的垃圾一并清掉
        _started = True
        return True




#-----------------------------------检测----------------------------------------

def check_car(distance):
    if distance < 0.05:
        return True
    else:
        return False



#------------------------主函数-------------------------------------------
def main():

    initlize()
    uart_init()
    clock = time.clock()

    while(True):
        clock.tick()
        img = sensor.snapshot()
        start = get_start()

        if start:
            for tag in img.find_apriltags(fx=f_x, fy=f_y, cx=c_x, cy=c_y): # defaults to TAG36H11
                img.draw_rectangle(tag.rect(), color = (255, 0, 0))
                img.draw_cross(tag.cx(), tag.cy(), color = (0, 255, 0))
                tag_x_distance , tag_y_distance , tag_z_distance , tag_x_rotate = get_local_info( tag )
                camera_goal = calculate_distance_rotate(tag_x_distance , tag_y_distance , tag_z_distance , tag_x_rotate )
                X_camera_goal = camera_goal [0] [0][0]
                Z_camera_goal = camera_goal [0] [2][2]
                rotato_camera_goal = math.atan(Z_camera_goal / X_camera_goal)
                distance_camera_goal = math.hypot(X_camera_goal , Z_camera_goal)
                send_distance_and_rotation(rotato_camera_goal , distance_camera_goal)    



if __name__ == "__main__":
    main()