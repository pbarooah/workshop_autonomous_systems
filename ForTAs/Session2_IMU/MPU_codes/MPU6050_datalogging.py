
import serial
import csv
import time

PORT = '/dev/cu.usbmodem11301'
BAUD_RATE = 9600

#arduino = serial.Serial('COM5', 9600)
# arduino = serial.Serial(PORT, BAUD_RATE)

file = open('IMU_Data.csv', 'w', newline='')
writer = csv.writer(file)

# CSV header
writer.writerow(['Time(s)', 'ax(g)', 'ay(g)', 'az(g)',
                 'gx(deg/s)', 'gy(deg/s)', 'gz(deg/s)'])

with serial.Serial(PORT, BAUD_RATE, timeout=1) as arduino:

    # Arduino may reset when serial port is opened
    time.sleep(2)
    arduino.reset_input_buffer()

    print("Collecting data. Press Ctrl-C to stop.")
    
    try:
        while True:
            data = arduino.readline().decode().strip().split(',')

            if len(data) == 7:
                writer.writerow(data)
                file.flush()
                
    except KeyboardInterrupt:
           print("\nData collection stopped.")
