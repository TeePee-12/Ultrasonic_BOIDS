# -*- coding: utf-8 -*-
"""
This is a stripped back / prototype version of the final HCSR04_ARRAY code.
It is a proof of concept of the stand-alone obstacle avoidance algorithm.
The flow of the algorith and methods used are not particularly representative
of the final HCSR04_ARRAY code. This code is to be used as a testbed and for troubleshooting.
This code will run alone without the boid algorithm, to allow for troubleshooting and testing new
obstacle avoidance parameters in isolation.

@author: Thomas
"""

import sys
import os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../../')))
import RPi.GPIO as GPIO
import asyncio
from sphero_sdk import SpheroRvrAsync
from sphero_sdk import SerialAsyncDal
from sphero_sdk import DriveFlagsBitmask
import time

loop = asyncio.get_event_loop()
rvr = SpheroRvrAsync(
    dal=SerialAsyncDal(
        loop
    )
)

detection_distance = 150
detection_exponent = 3
buffer_zone = 20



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



def distance(sensor, filter_distance=200, speed_of_sound_cm_s = 34300):

    trigger = sensorConfig[sensor][0]
    echo = sensorConfig[sensor][1]
    
    max_time = (2 * filter_distance) / speed_of_sound_cm_s  # Time for sound to travel the specified distance and back
    
    start_time = time.time()
    stop_time = time.time()
    GPIO.output(trigger, True)
    time.sleep(0.00001)
    GPIO.output(trigger, False)
    
    while GPIO.input(echo) == 0:
        start_time = time.time()

    while GPIO.input(echo) == 1:
        stop_time = time.time()
        if (stop_time - start_time) > max_time:
            break

    time_elapsed = stop_time - start_time
    distance = (time_elapsed * speed_of_sound_cm_s) / 2
    return distance

def get_distances(self):
    dist = {}
    for sensor in sensorConfig:
        dist[sensor] = distance(sensor)
    return dist
     
def update_heading(heading):
    distances = get_distances()  # Retrieve current sensor readings

    # Define the weight calculation based on distance
    def weight(d):
        if d > detection_distance:
            return 0
        else:
            return min((((detection_distance - d) / (detection_distance-buffer_zone))**detection_exponent),1)

    # Calculate weights for each sensor
    weights = {sensor: weight(dist) for sensor, dist in distances.items()}
    print(*(lambda d: [' '.join([k.ljust(max(len(k), len("{:.3g}".format(weight(d[k])))) + 1) for k in d.keys()]), ' '.join(["{:.3g}".format(weight(v)).rjust(max(len(k), len("{:.3g}".format(weight(v)))) + 1) for k, v in d.items()])])(get_distances()), sep='\n')

    # Find the sensor with the highest weight
    max_sensor, max_weight = max(weights.items(), key=lambda item: item[1])
    
    # Predefined impact of each sensor on heading adjustment
    sensor_heading_impact = {
        "RR": -30, "CR": -60, "C": 90, "CL": 60, "LL": 30
    }

    #Adjust centre heading impact based on nearest obstacle location
    if weights["RR"]+weights["CR"] > weights["LL"]+weights["CL"]:
        sensor_heading_impact["C"] = sensor_heading_impact["C"]*-1

    # Calculate heading adjustment as sum of individual sensor adjustments
    heading_adjustment = sum(sensor_heading_impact[sensor] * weight for sensor, weight in weights.items())
    print("Heading Adjustment: ",heading_adjustment)
    print("Heading Weight: ",max_weight)

    # Calculate new heading
    new_heading = heading_adjustment * max_weight + heading
    new_heading = new_heading%360
    
    print("New Heading: ",new_heading)

    
    speed = min(150,max((1-max_weight)*150,25))

    return int(new_heading), int(speed)


async def main():
    await rvr.wake()
    await rvr.reset_yaw()
    await asyncio.sleep(.5)
    heading = 0
    speed = 0
    while True:
        heading,speed = update_heading(heading)
        await rvr.drive_with_heading(speed, heading, 0)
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
    