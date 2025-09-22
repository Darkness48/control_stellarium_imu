import serial
import requests
import math
import sys

buf_length = 11
RxBuff = [0]*buf_length

AngleData = [0.0]*8

FrameState = 0
CheckSum = 0
start = 0
data_length = 0

acc = [0.0]*3
gyro = [0.0]*3
Angle = [0.0]*3

# Stellarium Move API
STELLARIUM_MOVE_URL = "http://localhost:8090/api/scripts/direct"
# Change the address to Stellarium PC IP

def moveToAltAzi(x_deg, y_deg):
    """Send the data to Stellarium"""
    payload = {"code": "core.moveToAltAzi("+str(y_deg*(-1))+","+str(x_deg*(-1)+90)+",0.1)"}
    try:
        r = requests.post(STELLARIUM_MOVE_URL, params=payload, timeout=1)
        if r.status_code == 200:
            #sys.stdout.write("\r"+" "*50)
            sys.stdout.write(f"\rMoved: Az={x_deg:.2f}°, Alt={y_deg:.2f}°  ")
            sys.stdout.flush()
        else:
            print("Error: Stellarium response:", r.text)
    except Exception as e:
        print("Request failed:", e)

def GetDataDeal(list_buf):
    global Angle
    if list_buf[buf_length - 1] != CheckSum:
        return
    if list_buf[1] == 0x53:
        for i in range(6):
            AngleData[i] = list_buf[2+i]
        Angle = get_angle(AngleData)

        roll, pitch, yaw = Angle
        moveToAltAzi(yaw, pitch)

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
    try:
        while True:
            RXdata = ser.read(1)
            if RXdata:
                RXdata = int(RXdata.hex(), 16)
                DueData(RXdata)
    except KeyboardInterrupt:
        print("\nProgram shutted")