# -*- coding: utf-8 -*-
"""
This script is used to calibrate and gather data on the 5 sensor array.
It is provided in this context to troubleshoot problems with the swarming or obstacle avoiding.

A common fault with the hardware setup was for a sensor to become disconnected or fail,
this script can be used to detect a faulty sensor - if polling a sensor results in infinite hanging, this indicates
either a disconnected or faulty sensor to investigate.
The printed logs can also be used to identify any sensor returning inaccurate readings.

@author: Thomas
"""
import os
import RPi.GPIO as GPIO
import time
#Setting the hardware pins connected to the ultrasonic sensors
GPIO.setmode(GPIO.BCM)
# PIN configuration connecting Ultrasonic Sensors to Raspberry Pi
# Value[0] is the Trigger Signal (GPIO OUT)
# Value[1] is the Echo Signal (GPIO IN)
sensorConfig = {"RR":(20,21),
                "CR":(19,26),
                "C":(5,6),
                "CL":(23,24),
                "LL":(17,27)}
for sensor in sensorConfig:
    #Set all trigger signal pins to GPIO.OUT
    GPIO.setup(sensorConfig[sensor][0], GPIO.OUT)
    #Set all echo signal pins to GPIO.IN
    GPIO.setup(sensorConfig[sensor][1], GPIO.IN)



def distance(sensor):
    trigger = sensorConfig[sensor][0]
    echo = sensorConfig[sensor][1]
    GPIO.output(trigger, True)
    time.sleep(0.00001)
    GPIO.output(trigger, False)
    start_time = time.time()
    stop_time = time.time()

    while GPIO.input(echo) == 0:
        start_time = time.time()

    while GPIO.input(echo) == 1:
        stop_time = time.time()

    time_elapsed = stop_time - start_time
    distance = (time_elapsed * 34300) / 2
    return distance

def get_distances():
    dist = {}
    for sensor in sensorConfig:
        print(f'Polling {sensor}')
        dist[sensor] = distance(sensor)
        print(f'Polling {sensor} Success')
    return dist
     

def main():
    logs_dir = '5_Sensor_Logs'
    if not os.path.exists(logs_dir):
        os.makedirs(logs_dir)
    distances = [20, 30, 50, 100, 200, 300]
    angles = [15, 30, 45, 60, 75, 90, 105, 120, 135, 150, 165]
    
    for d in distances:
        for theta in angles:
            print(f"Set up environment for Distance: {d}cm, Angle: {theta} degrees")
            input("Press Enter to start logging...")
    
            filename = os.path.join(logs_dir, f"5_Sensor_{d}_{theta}.csv")
            with open(filename, 'w') as log:
                log.write("time, LL, CL, C, CR, RR\n")
    
                for i in range(100):  # Log 100 samples
                    distances = get_distances()
                    data = f"{time.time_ns()}, {distances['LL']}, {distances['CL']}, {distances['C']}, {distances['CR']}, {distances['RR']}\n"
                    log.write(data)
    
                    # Update progress bar
                    progress = int((i + 1) / 100 * 100)
                    bar_length = 20  # You can adjust the length of the progress bar
                    bar = '#' * int(progress / 100 * bar_length) + '-' * (bar_length - int(progress / 100 * bar_length))
                    print(f"\r[{bar}] {progress}%", end='')
    
                    time.sleep(0.1)  # Wait for 1/10th of a second for 10Hz sample rate
    
                print("\nLogging complete.")

    
try:
    main()

except KeyboardInterrupt:

    print('Program ended by KeyboardInterrupt')

    GPIO.cleanup()