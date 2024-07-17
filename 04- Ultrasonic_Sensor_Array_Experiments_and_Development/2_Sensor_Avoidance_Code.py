# -*- coding: utf-8 -*-
"""
Created on Tue Mar 19 13:08:53 2024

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
        dist[sensor] = distance(sensor)
    return dist
     
def braitenberg(heading):
    distances = get_distances()  # Retrieve current sensor readings

    # Define the weight calculation based on distance
    def weight(d):
        if d > 150:
            return 0
        else:
            return (150 - d) / 130

    # Calculate weights for each sensor
    weights = {sensor: weight(dist) for sensor, dist in distances.items()}

    # Find the sensor with the highest weight
    max_sensor, max_weight = max(weights.items(), key=lambda item: item[1])

    # Predefined impact of each sensor on heading adjustment
    sensor_heading_impact = {
        "RR": -60, "CR": -75, "C": 90, "CL": 105, "LL": 120
    }

    # Calculate heading adjustment as sum of individual sensor adjustments
    heading_adjustment = sum(sensor_heading_impact[sensor] * weight for sensor, weight in weights.items())

    # Calculate new heading
    new_heading = (heading_adjustment * max_weight) + (heading * (1 - max_weight) / 2)

    return new_heading



def navigate(dist_r, dist_l):
    if dist_r < 20:
        print('turning right')
        return (2,255,1,255)        
    elif dist_l < 20:
        print('turning left')
        return(1,255,2,255)
    left_motor = 100
    if dist_r < 80:
        left_motor = int((dist_r/255)*255)
    right_motor = 100
    if dist_l < 80:
        right_motor = int((dist_l/255)*255)
    print('Motor power are {0} right and {1} left'.format(right_motor, left_motor)) 
    return 1,left_motor,1,right_motor 

async def main():
    await rvr.wake()
    await rvr.reset_yaw()
    await asyncio.sleep(.5)
    heading = 0
    speed = 100
    while True:
        heading = braitenberg(heading)
        rvr.drive_with_heading(speed=speed, heading=heading)
        await asyncio.sleep(.05)
        distances = get_distances()
        print(*(lambda d: [' '.join([k.ljust(max(len(k), len("{:.3g}".format(d[k]))) + 1) for k in d.keys()]), ' '.join(["{:.3g}".format(v).rjust(max(len(k), len("{:.3g}".format(v))) + 1) for k, v in d.items()])])(distances), sep='\n')

        
try:
    loop.run_until_complete(
        asyncio.gather(
            main()
        )
    )
except KeyboardInterrupt:
    print('Program ended by KeyboardInterrupt')
    GPIO.cleanup()
    