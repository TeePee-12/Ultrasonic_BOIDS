# -*- coding: utf-8 -*-
"""
HCSR04_ARRAY
This module is to be used in conjunction with the RVR swarming Boids code 'boid.py'.
This class handles the array of 5 ultrasonic sensors.

This class initialises an object that manages the 5 sensor array.

A new HCSR04_ARRAY object is created for each Boid within boid.py.
The calculate_heading_adjustment function should be called within Boid.py.
The resultant heading adjustment and weight is summed with the other Boid rules in boid.py.

Created on Tue Mar 19 13:08:53 2024

@author: Thomas Phelan z5349517
Created as part of engineering 4th year thesis project for the UNSW Canberra RAS Department.
"""
from assets import Constants as Cons  # for Constants and Global variables
import time
import math
from collections import deque
import RPi.GPIO as GPIO


class HCSR04_ARRAY:
    """
    A class to manage an array of 5 HCSR04 ultrasonic sensors.

    Attributes
    ----------
    detection_exponent : int
        Tunable Constant - The exponent used in the weight calculation for distance.
    buffer_zone : int
        Tunable Constant - The buffer zone distance within which full weight is applied.
    filter_distance : int
        Tunable Constant - The maximum distance for filtering outliers in measurements. Recommend no greater than 150cm.
        Higher values will degrade system performance
    speed_of_sound_cm_s : float
        Fixed Constant - Speed of sound in cm/s, used to calculate distance from time measurements.
    sensor_memory_size : int
        Tunable Constant - Size of the deque memory for each sensor to store recent sensor readings. Recommend 2-5.
        Larger values way degrade system performance, lower values may cause collisions.
    position : tuple or None
        The current position of the boid (x, y), initialized as None.
    heading : float or None
        The current heading of the boid in radians, initialized as None.
    velocity : tuple or None
        The current velocity of the boid (vx, vy), initialized as None.
    neighbour_positions : list or None
        A list of neighboring boid positions, initialized as None.
    sensorConfig : dict
        Constant - Hard Coded - Configuration of the sensors, including GPIO pins and angles.
    sensor_keys : list
        Constant - Hard Coded - List of sensor identifiers (e.g., "RR", "CR", "C", "CL", "LL").
    sensor_memory : dict
        Dictionary containing deque objects for each sensor to store recent sensor readings.
    sensor_heading_impact : dict
        Constant - Hard Coded - Dictionary of heading impact values for each sensor, which influence the heading adjustment.
    current_sensor_index : int
        Index to cycle through the sensors for reading distances.

    Methods
    -------
    __init__(self):
        Initializes the sensor array with default parameters and sets up the GPIO pins.
    sensor_setup(self):
        Configures the GPIO pins for all sensors in the array.
    distance(self, sensor):
        Takes a measurement from a given sensor.
    obstacle_or_neighbour(self, sensor, measurement):
        Determines whether a given sensor measurement corresponds to an obstacle or a neighboring boid.
    calculate_sensor_weight(self, d):
        Calculates the dynamic weight for a sensor reading based on its distance measurement.
    update_sensor_memory(self):
        Updates the memory of sensor readings.
    get_sensor_weights(self):
        Retrieves the most recent weights for each sensor from memory.
    calculate_heading_adjustment(self, position, heading, velocity, neighbour_positions):
        Calculates the heading adjustment based on sensor data and boid movement dynamics.
    """

    def __init__(self):
        """
        Initializes the HCSR04_ARRAY with the given detection parameters and sets up sensors.
        Tunable obstacle avoidance parameters are drawn from inputs_data.json, and handled with Constants.py
        """

        # Tunable parameters and constants from inputs_data.json
        self.detection_exponent = Cons.DETECTION_EXPONENT
        self.buffer_zone = Cons.BUFFER_ZONE
        self.filter_distance = Cons.FILTER_DISTANCE
        self.speed_of_sound_cm_s = Cons.SPEED_OF_SOUND * 100  # cm/s
        self.sensor_memory_size = Cons.SENSOR_MEMORY_SIZE

        # Boid temporal information, updated at each time step with swarm data
        self.position = None
        self.heading = None
        self.velocity = None
        self.neighbour_positions = None

        # Sensor configuration - hard coded data representing hardware configuration for each sensor
        # [0] is trigger GPIO connection pin
        # [1] is the echo GPIO connection pin
        # [2] is the physical direction the sensor faces relative to robot heading
        self.sensorConfig = {"RR": (20, 21, 30),
                             "CR": (19, 26, 15),
                             "C": (5, 6, 0),
                             "CL": (23, 24, -15),
                             "LL": (17, 27, -30)}

        self.sensor_keys = list(self.sensorConfig.keys())

        # Sensor memory for past readings
        self.sensor_memory = {key: deque([0] * self.sensor_memory_size) for key in self.sensorConfig.keys()}

        # Sensor heading impact factors
        self.sensor_heading_impact = {"RR": +30,
                                      "CR": +60,
                                      "C": -90,
                                      "CL": -60,
                                      "LL": -30}

        # Called once at initialisation to set all the sensor GPIO connections once
        self.sensor_setup()

        # This will increase by 1 at each time step
        self.current_sensor_index = 0

    def sensor_setup(self):
        """
        Configures the GPIO pins for all sensors in the array.

        Sets each trigger pin as GPIO.OUT and each echo pin as GPIO.IN.
        """
        GPIO.setmode(GPIO.BCM)
        for sensor in self.sensorConfig:
            GPIO.setup(self.sensorConfig[sensor][0], GPIO.OUT)
            GPIO.setup(self.sensorConfig[sensor][1], GPIO.IN)

    def distance(self, sensor):
        """
        Measures the distance to an obstacle for a given sensor.
        Uses filter distance to set a maximum polling time before returning the filter distance.

        Parameters
        ----------
        sensor : str
            The identifier of the sensor (e.g., "RR", "CR", "C", "CL", "LL").

        Returns
        -------
        float
            The measured distance to the obstacle in centimeters.
        """
        trigger = self.sensorConfig[sensor][0]
        echo = self.sensorConfig[sensor][1]

        # Filtering measurement distance
        max_time = (2 * self.filter_distance) / self.speed_of_sound_cm_s

        GPIO.output(trigger, True)
        time.sleep(0.00001)
        GPIO.output(trigger, False)

        start_time = time.time()
        timeout = start_time + max_time

        while GPIO.input(echo) == 0 and time.time() < timeout:
            start_time = time.time()

        # Will break out and return the filter distance if timeout is hit
        if time.time() >= timeout:
            return self.filter_distance + 1

        stop_time = time.time()
        timeout = stop_time + max_time

        while GPIO.input(echo) == 1 and time.time() < timeout:
            stop_time = time.time()

        if time.time() >= timeout:
            return self.filter_distance + 1

        time_elapsed = stop_time - start_time
        distance = (time_elapsed * self.speed_of_sound_cm_s) / 2
        return distance

    def obstacle_or_neighbour(self, sensor, measurement):
        """
        Determines whether the measured object is an obstacle or a neighboring boid.
        Will return the same measurement if there are no neighbouring boids where the obstacle has been detected.
        Will return the maximum filter distance if the measurement has detected a neighbouring boid.

        Parameters
        ----------
        sensor : str
            The identifier of the sensor (e.g., "RR", "CR", "C", "CL", "LL").
        measurement : float
            The measured distance to the object.

        Returns
        -------
        float
            Measured Obstacle distance, or maximum filter distance if a neighbour is detected
        """

        half_detection_angle = 0.5 * Cons.SENSOR_DETECTION_ANGLE
        heading_deg = math.degrees(self.heading)

        # Calculate relative angle and distance of neighbouring boids in the swarm
        relative_positions = [(neighbor[0] - self.position[0], neighbor[1] - self.position[1]) for neighbor in
                              self.neighbour_positions]
        distances_to_neighbors = [math.sqrt(rp[0] ** 2 + rp[1] ** 2) for rp in relative_positions]
        angles_to_neighbors = [math.degrees(math.atan2(rp[1], rp[0])) for rp in relative_positions]

        # Compare distance to each neighbouring boid to see if it is within the range of the sensor
        for rp, dtn, atn in zip(relative_positions, distances_to_neighbors, angles_to_neighbors):
            if dtn >= self.filter_distance:
                continue

            # if the of the neighbouring boid is within range
            # check if any neighbours are within the sensors detection arc
            neighbor_angle = ((atn - heading_deg) + 180) % 360 - 180
            sensor_angle = self.sensorConfig[sensor][2]
            if (sensor_angle - half_detection_angle) < neighbor_angle < (sensor_angle + half_detection_angle):

                # If there is a neighbour within the detection arc, test if it is the same disstance as the sensor reading
                # Return the filter distance if we have detected a neighbour
                # A filter distance measurement results in no impact to heading adjustment
                if (measurement - Cons.DISTANCE_UNCERTAINTY) < dtn < (measurement + Cons.DISTANCE_UNCERTAINTY):
                    measurement = self.filter_distance

        return measurement

    def calculate_sensor_weight(self, d):
        """
        Calculates the weight of a sensor reading based on its distance to the obstacle.
        Measurements are pre-adjusted to the filter distance by other functions prior to calculating their weight.
        A measurement equal to or greater than filter distance will result in zero.

        Parameters
        ----------
        d : float
            The distance to the obstacle.

        Returns
        -------
        float
            The calculated weight for the sensor reading.
        """
        if d > self.filter_distance:
            return 0
        else:
            return min(
                (((self.filter_distance - d) / (self.filter_distance - self.buffer_zone)) ** self.detection_exponent),
                1)

    def update_sensor_memory(self):
        """
        Updates the sensor array distance readings and maintains sensor memory.

        Updates memory queues for two sensors, each sampled in sequence, and stores
        weighted values of recent sensor readings.

        Returns
        -------
        None
        """
        current_sensor_a = self.sensor_keys[self.current_sensor_index % 5]
        current_sensor_b = self.sensor_keys[(self.current_sensor_index + 2) % 5]
        self.current_sensor_index = (self.current_sensor_index + 1) % 5

        current_reading_a = self.distance(current_sensor_a)
        current_reading_a = self.obstacle_or_neighbour(current_sensor_a, current_reading_a)
        current_reading_weight_a = self.calculate_sensor_weight(current_reading_a)
        self.sensor_memory[current_sensor_a].appendleft(current_reading_weight_a)
        self.sensor_memory[current_sensor_a].pop()

        current_reading_b = self.distance(current_sensor_b)
        current_reading_b = self.obstacle_or_neighbour(current_sensor_b, current_reading_b)
        current_reading_weight_b = self.calculate_sensor_weight(current_reading_b)
        self.sensor_memory[current_sensor_b].appendleft(current_reading_weight_b)
        self.sensor_memory[current_sensor_b].pop()

    def get_sensor_weights(self):
        """
        Retrieves the most recent non-zero weight from each sensor's memory.

        For each sensor, checks the most recent memory for non-zero values, scaled inversely
        to the age of the reading.

        Returns
        -------
        dict
            Dictionary of sensor weights.
        """
        sensor_weights = {key: 0 for key in self.sensorConfig.keys()}
        for sensor in self.sensorConfig.keys():
            N = len(self.sensor_memory[sensor])
            for n in range(N):
                weight = self.sensor_memory[sensor][n]
                if weight > 0:
                    sensor_weights[sensor] = weight * (1 - ((n / N) ** 4))
                    break
        return sensor_weights

    def calculate_heading_adjustment(self, position, heading, velocity, neighbour_positions):
        """
        Calculates the heading adjustment based on sensor data and boid movement dynamics.
        This is the function called externally in boid.py.

        The sensor readings are updated, and weights are calculated. Based on these sensor
        weights, a heading adjustment is determined by combining the impacts from all sensors.

        Parameters
        ----------
        position : tuple
            The current position of the boid (x, y).
        heading : float
            The current heading of the boid in radians.
        velocity : tuple
            The current velocity of the boid (vx, vy).
        neighbour_positions : list
            A list of neighboring boid positions.

        Returns
        -------
        tuple
            A tuple containing the heading adjustment and the speed adjustment.
        """
        self.position = position
        self.heading = heading
        self.velocity = velocity
        self.neighbour_positions = neighbour_positions

        self.update_sensor_memory()

        weights = self.get_sensor_weights()

        max_sensor, max_weight = max(weights.items(), key=lambda item: item[1])

        if weights["RR"] + weights["CR"] > weights["LL"] + weights["CL"]:
            self.sensor_heading_impact["C"] = self.sensor_heading_impact["C"] * -1

        # Calculate the relative heading adjustment
        heading_adjustment = sum(self.sensor_heading_impact[sensor] * weight for sensor, weight in weights.items())

        # Convert the relative heading adustment into a vector force for the boid algorithm
        mag = math.sqrt(velocity[0] ** 2 + velocity[1] ** 2)
        hdg = math.degrees(math.atan2(velocity[1], velocity[0]))
        new_hdg = math.radians((hdg + heading_adjustment) % 360)
        obstacle_avoidance_force = (mag * math.cos(new_hdg), mag * math.sin(new_hdg))

        return obstacle_avoidance_force, max_weight
