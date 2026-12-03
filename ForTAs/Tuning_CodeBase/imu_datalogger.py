
import serial
import csv
import os

# =====================================================
# SERIAL CONFIGURATION
# =====================================================
SERIAL_PORT = '/dev/cu.usbmodem1201'
BAUD_RATE = 115200

# =====================================================
# FILE CONFIGURATION
# =====================================================
DATA_DIR = './data'
CSV_FILE = os.path.join(DATA_DIR, 'IMU_Data.csv')

# Create data directory if it does not exist
os.makedirs(DATA_DIR, exist_ok=True)



# =====================================================
# START RECORDING
# =====================================================
arduino = None
file = None

try:
    # Open serial connection
    arduino = serial.Serial(
        port=SERIAL_PORT,
        baudrate=BAUD_RATE,
        timeout=1
    )

    # Open CSV file
    file = open(CSV_FILE, 'a', newline='')
    writer = csv.writer(file)


    print("\nRecording IMU data...")
    print(f"Saving to: {CSV_FILE}")
    print("Press Ctrl+C to stop recording.\n")

    count = 0

    while True:

        # Read serial data
        raw_data = arduino.readline()

        if not raw_data:
            continue

        try:
            data = raw_data.decode('utf-8').strip().split(',')

            # Validate number of columns
            if len(data) <= 6:
                continue

            if count != 0:
                data = [float(x) for x in data]

            # Write data to CSV
            writer.writerow(data)
            file.flush()

            print(f"Samples: {count} | Data: {data}")
            count += 1

        except (UnicodeDecodeError, ValueError):
            # Ignore invalid or corrupted serial data
            continue

except KeyboardInterrupt:
    print("\n\nRecording interrupted by user (Ctrl+C).")

except serial.SerialException as e:
    print(f"\nSerial communication error: {e}")

except Exception as e:
    print(f"\nUnexpected error: {e}")

finally:

    # Close CSV file
    if file is not None and not file.closed:
        file.close()

    # Close serial connection
    if arduino is not None and arduino.is_open:
        arduino.close()

    print("\nRecording stopped.")
    print(f"Total samples recorded: {count if 'count' in locals() else 0}")
    print(f"CSV file saved at: {CSV_FILE}")
