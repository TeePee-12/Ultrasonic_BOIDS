# -*- coding: utf-8 -*-
"""
Created on Tue Apr  9 11:58:03 2024

@author: Thomas
"""


import sys

import os

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../../')))


import RPi.GPIO as GPIO

import asyncio


from sphero_sdk import SpheroRvrAsync

from sphero_sdk import SerialAsyncDal

import time

loop = asyncio.get_event_loop()

rvr = SpheroRvrAsync(

    dal=SerialAsyncDal(

        loop

    )

)

GPIO.setmode(GPIO.BCM)


right_trigger = 20

right_echo = 21

left_trigger = 23

left_echo = 24


GPIO.setup(left_trigger, GPIO.OUT)

GPIO.setup(left_echo, GPIO.IN)

GPIO.setup(right_trigger, GPIO.OUT)

GPIO.setup(right_echo, GPIO.IN)

def distance_left():

    GPIO.output(left_trigger, True)


    time.sleep(0.00001)

    GPIO.output(left_trigger, False)


    start_time = time.time()

    stop_time = time.time()


    while GPIO.input(left_echo) == 0:

        start_time = time.time()


    while GPIO.input(left_echo) == 1:

        stop_time = time.time()


    time_elapsed = stop_time - start_time


    distance = (time_elapsed * 34300) / 2

    return distance



def distance_right():

    GPIO.output(right_trigger, True)


    time.sleep(0.00001)

    GPIO.output(right_trigger, False)


    start_time = time.time()

    stop_time = time.time()


    while GPIO.input(right_echo) == 0:

        start_time = time.time()


    while GPIO.input(right_echo) == 1:

        stop_time = time.time()


    time_elapsed = stop_time - start_time


    distance = (time_elapsed * 34300) / 2

    return distance
    

async def main():
    print(1)
    await rvr.wake()
    print(2)
    await rvr.reset_yaw()
    print(3)
    await asyncio.sleep(.5)
    print(4)
    
    logs_dir = '2_Sensor_Logs'
    if not os.path.exists(logs_dir):
        os.makedirs(logs_dir)
    distances = [20, 30, 50, 100, 200, 300]
    angles = [-15, -30, -45, -60, -75, 90, 75, 60, 45, 30, 15]    
    for d in distances:
        for theta in angles:
            print(f"Set up environment for Distance: {d}cm, Angle: {theta} degrees")
            input("Press Enter to start logging...")

            filename = os.path.join(logs_dir, f"2_Sensor_{d}_{theta}.csv")
            with open(filename, 'w') as log:
                log.write("time, Left, Right\n")

                for i in range(100):  # Log 100 samples
                    dist_r = distance_right()
                    dist_l = distance_left()
                    data = f"{time.time_ns()}, {dist_r}, {dist_l}\n"
                    log.write(data)
                
                    # Update progress bar
                    progress = int((i + 1) / 100 * 100)
                    bar_length = 20  # You can adjust the length of the progress bar
                    bar = '#' * int(progress / 100 * bar_length) + '-' * (bar_length - int(progress / 100 * bar_length))
                    print(f"\r[{bar}] {progress}%", end='')
                
                    await asyncio.sleep(0.1)  # Wait for 1/10th of a second for 10Hz sample rate

                print("\nLogging complete.")
    
try:

    loop.run_until_complete(

        asyncio.gather(

            main()

        )

    )

except KeyboardInterrupt:

    print('Program ended by KeyboardInterrupt')

    GPIO.cleanup()