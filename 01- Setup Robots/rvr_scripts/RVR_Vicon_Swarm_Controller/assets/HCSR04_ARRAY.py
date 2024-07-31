# -*- coding: utf-8 -*-
"""
HCSR04_ARRAY
This module is to be used in conjunction with the RVR swarming BOIDS code.
This class handles the array of 5 ultrasonic sensors.

A new HCSR04_ARRAY object should be created for each BOID.
The calculate_heading_adjustment function should be called within Boid_Rules.py.
The resultant heading adjustment should be weighted and summed with the other BOID rules.

Created on Tue Mar 19 13:08:53 2024

@author: Thomas Phelan z5349517
Created as part of engineering 4th year thesis project for the UNSW Canberra RAS Department.
"""
from assets import Constants as Cons            # for Constants and Global variables
import time
import math
import RPi.GPIO as GPIO


class HCSR04_ARRAY:
    """
    A class to manage an array of 5 HCSR04 ultrasonic sensors.

    Attributes:
    ----------
    detection_distance : int
        The distance at which objects are detected (default is 150 cm).
    detection_exponent : int
        The exponent used in the weight calculation for distance (default is 3).
    buffer_zone : int
        The buffer zone distance within which full weight is applied (default is 20 cm).
    filter_distance : int
        The maximum distance for filtering outliers in measurements (default is 200 cm).

    Methods:
    -------
    __init__(self, detection_distance=150, detection_exponent=3, buffer_zone=20, filter_distance=200):
        Initializes the sensor array with the given parameters and sets up the GPIO pins.

    sensor_setup(self):
        Configures the GPIO pins for all sensors in the array.

    distance(self, sensor):
        Measures the distance to an obstacle for a given sensor.

    get_distances(self):
        Retrieves the distance measurements for all sensors in the array.

    calculate_heading_adjustment(self):
        Calculates the heading adjustment based on the sensor measurements.
    """

    def __init__(self):
        """
        Initializes the HCSR04_ARRAY with the given detection parameters and sets up sensors.

        Parameters:
        ----------
        detection_distance : int, optional
            The distance at which objects are detected (default is 150).
        detection_exponent : int, optional
            The exponent used in the weight calculation for distance (default is 3).
        buffer_zone : int, optional
            The buffer zone distance within which full weight is applied (default is 20).
        filter_distance : int, optional
            The maximum distance for filtering outliers in measurements (default is 200).
        """
        self.detection_distance = Cons.DETECTION_DISTANCE
        self.detection_exponent = Cons.DETECTION_EXPONENT
        self.buffer_zone = Cons.BUFFER_ZONE
        self.filter_distance = Cons.FILTER_DISTANCE
        self.speed_of_sound_cm_s = Cons.SPEED_OF_SOUND * 100  # multiply by 100 for cm/s
        self.sensor_angular_range = Cons.SENSOR_ARRAY_ANGULAR_RANGE
        self.detection_angle = Cons.SENSOR_DETECTION_ANGLE
        self.distance_uncertainty = Cons.DISTANCE_UNCERTAINTY

        # PIN configuration connecting Ultrasonic Sensors to Raspberry Pi
        # Value[0] is the Trigger Signal (GPIO OUT)
        # Value[1] is the Echo Signal (GPIO IN)
        # Value[2] is the angle from the centre of the robot that the sensor is aimed
        # TODO Confirm correct use of +/- sign on angle within BOID coordinate system
        # WARNING: GPIO Pin number is not the physical pin number! Check the Raspberry Pi Pin Diagram.
        self.sensorConfig = {"RR": (20, 21, 30),
                             "CR": (19, 26, 15),
                             "C": (5, 6, 0),
                             "CL": (23, 24, -15),
                             "LL": (17, 27, -30)}

        # Predefined impact of each sensor on heading adjustment
        # Sensor "C" may be multiplied by -1 during heading adjustment calculation as required
        # TODO Confirm correct use of +/- sign on angle within BOID coordinate system
        self.sensor_heading_impact = {"RR": +30,
                                      "CR": +60,
                                      "C": -90,
                                      "CL": -60,
                                      "LL": -30}

        self.sensor_setup()

    def sensor_setup(self):
        """
        Configures the GPIO pins for all sensors in the array.

        Sets each trigger pin as GPIO.OUT and each echo pin as GPIO.IN.
        """
        GPIO.setmode(GPIO.BCM)
        for sensor in self.sensorConfig:
            # Set all trigger signal pins to GPIO.OUT
            GPIO.setup(self.sensorConfig[sensor][0], GPIO.OUT)
            # Set all echo signal pins to GPIO.IN
            GPIO.setup(self.sensorConfig[sensor][1], GPIO.IN)

    def distance(self, sensor):
        """
        Measures the distance to an obstacle for a given sensor.

        Parameters:
        ----------
        sensor : str
            The identifier of the sensor (e.g., "RR", "CR", "C", "CL", "LL").

        Returns:
        -------
        float
            The measured distance to the obstacle in centimeters.
        """
        trigger = self.sensorConfig[sensor][0]
        echo = self.sensorConfig[sensor][1]

        # Time for sound to travel the specified distance and back
        max_time = (2 * self.filter_distance) / self.speed_of_sound_cm_s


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
        distance = (time_elapsed * self.speed_of_sound_cm_s) / 2
        return distance

    def get_distances(self):
        """
        Retrieves the distance measurements for all sensors in the array.

        Returns:
        -------
        dict
            A dictionary containing the distances measured by each sensor.
        """
        dist = {}
        for sensor in self.sensorConfig:
            dist[sensor] = self.distance(sensor)
        return dist

    def calculate_heading_adjustment(self, position, heading, velocity, neighbour_positions):
        """
        Calculates the heading adjustment based on the sensor measurements.

        This function should be called within Boid_Rules.py. The resultant heading
        adjustment should be weighted and summed with the other BOID rules.

        Returns:
        -------
        tuple
            A tuple containing the heading adjustment and the speed adjustment.
        """
        distances = self.get_distances()  # Retrieve current sensor readings
        # Compare relative positions of neighbours with the sensor readings
        # Avoid false positive obstacle detection of a neighbour
        # Iterate through all neighbouring boids, determine if each neighbour is within detection range
        for neighbor in neighbour_positions:
            # Calculate relative position, distance, and heading angle in degrees
            #TODO Confirm distance units of the relative position, adjust to cm as needed
            relative_position = [neighbor[0] - position[0], neighbor[1] - position[1]]
            distance_to_neighbor = math.sqrt(relative_position[0] ** 2 + relative_position[1] ** 2)
            if distance_to_neighbor > self.filter_distance:
                continue
            angle_to_neighbor = math.degrees(math.atan2(relative_position[1], relative_position[0]))
            neighbor_angle = ((angle_to_neighbor - math.degrees(heading))+180) % 360 - 180
            if abs(angle_to_neighbor) > self.sensor_angular_range:
                continue

            # If neighbour within detection range, determine which sensors have detected it
            # Change the sensor reading so that it is ignored and weighted as zero when calculating heading adjustment
            for sensor, distance in distances.items():
                if (self.sensorConfig[sensor][2] - (0.5*self.detection_angle)) < angle_to_neighbor < (self.sensorConfig[sensor][2] + (0.5*self.detection_angle)):
                    if (distance - self.distance_uncertainty) < distance_to_neighbor < (distance + self.distance_uncertainty):
                        distances[sensor] = self.filter_distance + 1  # Set distance greater than filter threshold so it is ignored

        def weight(d):
            if d > self.detection_distance:
                return 0
            else:
                return min((((self.detection_distance - d) / (
                        self.detection_distance - self.buffer_zone)) ** self.detection_exponent), 1)

        # Weight each sensor based on proximity of detected obstacle
        weights = {sensor: weight(dist) for sensor, dist in distances.items()}

        # Find the sensor with the highest weight
        # used for dynamically weighting the obstacle avoidance vector in Boid.py
        max_sensor, max_weight = max(weights.items(), key=lambda item: item[1])

        # Multiply each sensor heading impact by its weight
        if weights["RR"] + weights["CR"] > weights["LL"] + weights["CL"]:
            self.sensor_heading_impact["C"] = self.sensor_heading_impact["C"] * -1

        # Calculate heading adjustment as sum of individual sensor adjustments
        heading_adjustment = sum(self.sensor_heading_impact[sensor] * weight for sensor, weight in weights.items())

        # Convert the current velocity to angle and magnitude
        mag = math.sqrt(velocity[0] ** 2 + velocity[1] ** 2)
        hdg = math.degrees(math.atan2(velocity[1], velocity[0]))

        new_hdg = math.radians((hdg + heading_adjustment) % 360)

        obstacle_avoidance_force = (mag * math.cos(new_hdg), mag * math.sin(new_hdg))

        # print(f"{'Initial Velocity:':<25} ({velocity[0]:.2f}, {velocity[1]:.2f})")
        # print(
        #     f"{'Obstacle Avoidance Force:':<25} ({obstacle_avoidance_force[0]:.2f}, {obstacle_avoidance_force[1]:.2f})")
        # print(f"{'Initial Heading:':<25} {hdg:.2f} degrees")
        # print(f"{'Heading Adjustment:':<25} {heading_adjustment:.2f} degrees")
        # print(f"{'New Heading:':<25} {new_hdg:.2f} degrees")

        return obstacle_avoidance_force, max_weight
