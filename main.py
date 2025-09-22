# coding: UTF-8
import serial
import requests
import math

buf_length = 11
RxBuff = [0]*buf_length

ACCData = [0.0]*8
GYROData = [0.0]*8
AngleData = [0.0]*8

FrameState = 0
CheckSum = 0
start = 0
data_length = 0

acc = [0.0]*3
gyro = [0.0]*3
Angle = [0.0]*3

# Stellarium Move API
STELLARIUM_MOVE_URL = "http://localhost:8090/api/main/move"
# Stellarium PC IP 주소로 교체하세요

# 이전 각도 저장 (delta 계산용)
prev_yaw = 0.0
prev_pitch = 0.0

def move_orientation(delta_x_deg, delta_y_deg):
    """Stellarium로 상대 이동 전송"""
    payload = {"x": delta_x_deg, "y": delta_y_deg}
    try:
        r = requests.post(STELLARIUM_MOVE_URL, params=payload, timeout=1)
        if r.status_code == 200:
            print(f"Moved: ΔAz={delta_x_deg:.2f}°, ΔAlt={delta_y_deg:.2f}°")
        else:
            print("Error: Stellarium response:", r.text)
    except Exception as e:
        print("Request failed:", e)

def send_orientation_delta(yaw_deg, pitch_deg):
    """현재 각도와 이전 각도를 비교해 delta 전송"""
    global prev_yaw, prev_pitch
    delta_yaw = yaw_deg - prev_yaw
    delta_pitch = pitch_deg - prev_pitch
    move_orientation(delta_yaw, delta_pitch)
    prev_yaw = yaw_deg
    prev_pitch = pitch_deg

def GetDataDeal(list_buf):
    global acc, gyro, Angle
    if list_buf[buf_length - 1] != CheckSum:
        return
    if list_buf[1] == 0x51:
        for i in range(6):
            ACCData[i] = list_buf[2+i]
        acc = get_acc(ACCData)
    elif list_buf[1] == 0x52:
        for i in range(6):
            GYROData[i] = list_buf[2+i]
        gyro = get_gyro(GYROData)
    elif list_buf[1] == 0x53:
        for i in range(6):
            AngleData[i] = list_buf[2+i]
        Angle = get_angle(AngleData)

        roll, pitch, yaw = Angle
        print(f"Roll={roll:.2f}, Pitch={pitch:.2f}, Yaw={yaw:.2f}")
        send_orientation_delta(yaw, pitch)

def DueData(inputdata):
    global start, CheckSum, data_length
    if inputdata == 0x55 and start == 0:
        start = 1
        data_length = 11
        CheckSum = 0
        for i in range(11):
            RxBuff[i] = 0
    if start == 1:
        CheckSum += inputdata
        RxBuff[buf_length-data_length] = inputdata
        data_length = data_length - 1
        if data_length == 0:
            CheckSum = (CheckSum-inputdata) & 0xff
            start = 0
            GetDataDeal(RxBuff)

def get_acc(datahex):
    axl, axh, ayl, ayh, azl, azh = datahex[0:6]
    k_acc = 16.0
    acc_x = (axh << 8 | axl) / 32768.0 * k_acc
    acc_y = (ayh << 8 | ayl) / 32768.0 * k_acc
    acc_z = (azh << 8 | azl) / 32768.0 * k_acc
    if acc_x >= k_acc: acc_x -= 2 * k_acc
    if acc_y >= k_acc: acc_y -= 2 * k_acc
    if acc_z >= k_acc: acc_z -= 2 * k_acc
    return acc_x, acc_y, acc_z

def get_gyro(datahex):
    wxl, wxh, wyl, wyh, wzl, wzh = datahex[0:6]
    k_gyro = 2000.0
    gyro_x = (wxh << 8 | wxl) / 32768.0 * k_gyro
    gyro_y = (wyh << 8 | wyl) / 32768.0 * k_gyro
    gyro_z = (wzh << 8 | wzl) / 32768.0 * k_gyro
    if gyro_x >= k_gyro: gyro_x -= 2 * k_gyro
    if gyro_y >= k_gyro: gyro_y -= 2 * k_gyro
    if gyro_z >= k_gyro: gyro_z -= 2 * k_gyro
    return gyro_x, gyro_y, gyro_z

def get_angle(datahex):
    rxl, rxh, ryl, ryh, rzl, rzh = datahex[0:6]
    k_angle = 180.0
    angle_x = (rxh << 8 | rxl) / 32768.0 * k_angle
    angle_y = (ryh << 8 | ryl) / 32768.0 * k_angle
    angle_z = (rzh << 8 | rzl) / 32768.0 * k_angle
    if angle_x >= k_angle: angle_x -= 2 * k_angle
    if angle_y >= k_angle: angle_y -= 2 * k_angle
    if angle_z >= k_angle: angle_z -= 2 * k_angle
    return angle_x, angle_y, angle_z

if __name__ == '__main__':
    port = 'COM4'
    baud = 9600
    ser = serial.Serial(port, baud, timeout=0.5)
    print("Serial opened:", ser.is_open)
    while True:
        RXdata = ser.read(1)
        if RXdata:
            RXdata = int(RXdata.hex(), 16)
            DueData(RXdata)
