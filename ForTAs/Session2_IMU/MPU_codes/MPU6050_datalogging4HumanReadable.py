
import serial
import time
import pandas as pd

PORT = '/dev/cu.usbmodem11301'
BAUD_RATE = 9600

columns = [
    'time',
    'ax_g', 'ay_g', 'az_g',
    'gx_ds', 'gy_ds', 'gz_ds'
]

data = []

with serial.Serial(PORT, BAUD_RATE, timeout=1) as arduino:

    # Arduino may reset when serial port is opened
    time.sleep(2)
    arduino.reset_input_buffer()

    print("Collecting data. Press Ctrl-C to stop.")

    try:
        while True:
            raw = arduino.readline()
            print(repr(raw))
    
            line = raw.decode('utf-8', errors='ignore').strip()
            print(line)    
            if not line:
                continue

            try:
                # Split comma-separated fields
                fields = line.split(',')

                # Extract numerical values after each colon
                values = [
                    float(field.split(':')[1])
                    for field in fields
                ]

                if len(values) == len(columns):
                    data.append(values)
                    print(values)

            except (ValueError, IndexError):
                # Ignore malformed or incomplete lines
                continue

    except KeyboardInterrupt:
        print("\nData collection stopped.")

df = pd.DataFrame(data, columns=columns)

print(f"\nCollected {len(df)} samples.")

df.to_csv('imu_data.csv', index=False)

print("Data saved to imu_data.csv")
