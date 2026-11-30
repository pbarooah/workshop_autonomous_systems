
import serial
import csv

arduino = serial.Serial('COM5', 9600)

file = open('IMU_Data.csv', 'w', newline='')
writer = csv.writer(file)

# CSV header
writer.writerow(['Time(s)', 'ax(g)', 'ay(g)', 'az(g)',
                 'gx(deg/s)', 'gy(deg/s)', 'gz(deg/s)'])

print("Recording IMU data... Press Ctrl+C to stop.")

while True:
    data = arduino.readline().decode().strip().split(',')

    if len(data) == 7:
        writer.writerow(data)
        file.flush()
