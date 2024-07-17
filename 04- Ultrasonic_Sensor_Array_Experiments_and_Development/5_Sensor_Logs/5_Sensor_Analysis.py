# -*- coding: utf-8 -*-
"""
Created on Thu Apr 11 12:20:24 2024

@author: Thomas
"""

import os
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import cm
import matplotlib.colors as mcolors
from mpl_toolkits.mplot3d import Axes3D
from scipy.interpolate import griddata

def process_file(filepath):
    """ Process a single file to get the average and variance of the readings, with filtering. """
    df = pd.read_csv(filepath)
    df.columns = df.columns.str.strip()  # Strip any extra spaces from column names
    

    return df.mean(), df.var()


def aggregate_data(folder_path):
    """ Aggregate data by distance and angle, with optional filtering based on a threshold. """
    data = {}
    for filename in os.listdir(folder_path):
        if filename.endswith(".csv"):
            filepath = os.path.join(folder_path, filename)
            averages, variances = process_file(filepath)
            
            # Extract distance and angle from the filename
            parts = filename.split('_')
            distance, angle = int(parts[2]), int(parts[3].split('.')[0])
            
            if distance not in data:
                data[distance] = {}
            data[distance][angle] = {'averages': averages, 'variances': variances}
    return data

def plot_bar_chart(data, distance):
    angles = sorted(data.keys())
    labels = [f'{angle}°' for angle in angles]
    x = np.arange(len(labels)) * 2.5  # Spacing out groups of bars
    width = 0.35
    sensors = ["LL", "CL", "C", "CR", "RR"]
    colors = list(mcolors.LinearSegmentedColormap.from_list(None, ["orange", "purple"])(np.linspace(0, 1, len(sensors))))

    fig, ax = plt.subplots(figsize=(8,5))
    for i, angle in enumerate(angles):
        for j, sensor in enumerate(sensors):
            # Corrected indexing for Pandas Series
            if sensor in data[angle]['averages'].index and sensor in data[angle]['variances'].index:
                avg_val = data[angle]['averages'][sensor]
                var_val = data[angle]['variances'][sensor]
                error = np.sqrt(var_val)
                ax.bar(x[i] - width*2 + j*width, avg_val, yerr=error, width=width, color=colors[j], label=f'{sensor}' if i == 0 else "")
    
    error_legend = plt.errorbar([], [], yerr=1, fmt='|', color='black', capsize=10, label='Variance')            
    
    ax.legend(loc='lower center', bbox_to_anchor=(0.5, -0.2), ncol=6, fancybox=False, shadow=False)
    
    ax.grid(which='major', linestyle='-', linewidth='0.5', color='gray')  # Major grid
    ax.grid(which='minor', linestyle=':', linewidth='0.5', color='gray')  # Minor grid
    
    ax.grid(True)
    ax.set_xlabel('Angle')
    ax.set_ylabel('Distance (cm)')
    ax.set_title(f'Average Sensor Readings at {distance}cm\n 5 Sensor Array')
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylim(1, 1000)
    ax.set_yscale('log')
    #ax.grid(True)

    filename = f'5_sensor_{distance}.pdf'
    plt.savefig(filename, format='pdf', dpi=300)
    plt.show()



def calculate_errors(data, discard=False):
    """ Calculate average and maximum absolute errors for each distance-angle pair for 5 sensors.
        If discard is True, individual sensor readings above 200cm are ignored. """
    avg_errors = {}
    max_errors = {}
    sensors = ["LL", "CL", "C", "CR", "RR"]

    for distance, angles in data.items():
        for angle, stats in angles.items():
            actual_distance = distance
            sensor_errors = []

            for sensor in sensors:
                sensor_reading = stats['averages'][sensor]
                if not discard or (discard and sensor_reading <= 150):
                    error_sensor = np.abs(actual_distance - sensor_reading)
                    sensor_errors.append(error_sensor)

            if distance not in avg_errors:
                avg_errors[distance] = {}
                max_errors[distance] = {}

            if sensor_errors:  # Check if there are valid sensor readings
                avg_errors[distance][angle] = np.mean(sensor_errors)
                max_errors[distance][angle] = np.max(sensor_errors)
            else:  # If all sensor readings are discarded
                avg_errors[distance][angle] = None
                max_errors[distance][angle] = None

    return avg_errors, max_errors




def plot_heatmap(errors, title):
    """ Plot a 2D heatmap for the provided error data. """
    # Create a grid of distances and angles
    distances = sorted(errors.keys())
    angles = sorted({angle for data in errors.values() for angle in data.keys()})
    
    # Prepare data for heatmap
    heatmap_data = np.zeros((len(distances), len(angles)))
    for i, distance in enumerate(distances):
        for j, angle in enumerate(angles):
            if angle in errors[distance]:
                heatmap_data[i, j] = errors[distance][angle]
            else:
                heatmap_data[i, j] = np.nan  # for missing data

    # Plot heatmap
    fig, ax = plt.subplots()
    cax = ax.imshow(heatmap_data, cmap=cm.viridis, aspect='auto', origin='lower',
                    extent=[min(angles), max(angles), min(distances), max(distances)])
    
    # Set x-axis ticks at intervals of 15 degrees
    ax.set_xticks(np.arange(min(angles), max(angles) + 1, 15))

    
    ax.set_xlabel('Angle (degrees)')
    ax.set_ylabel('Distance (cm)')
    ax.set_title(title)
    fig.colorbar(cax, ax=ax, label='Error (cm)')
    
    filename = f'2_sensor_{title}.pdf'
    plt.savefig(filename, format='pdf', dpi=300)
    plt.show()


def plot_polar_heatmap(errors, filename, title, VMAX=None):
    """ Plot a polar heatmap for the provided error data, showing only 0-180 degrees. """
    # Create a grid of distances and angles in radians
    distances = sorted(errors.keys())
    angles = sorted({angle for data in errors.values() for angle in data.keys()})
    angle_radians = np.radians(angles)  # Convert angles to radians for polar plot

    # Prepare data for heatmap
    heatmap_data = np.full((len(distances), len(angles)), np.nan)  # Use nan for missing data
    for i, distance in enumerate(distances):
        for j, angle in enumerate(angles):
            if angle in errors[distance]:
                heatmap_data[i, j] = errors[distance][angle]

    # Create meshgrid for polar plot
    distance_c, angle_c = np.meshgrid(distances, angle_radians)

    # Plot polar heatmap
    fig, ax = plt.subplots(subplot_kw={'projection': 'polar'}, figsize=(8, 6))  # Increase figure size
    cax = ax.pcolormesh(angle_c, distance_c, heatmap_data.T, cmap=cm.viridis, vmax=VMAX)  # Transpose data to match grid

    # Rotate the plot and set the angular limits
    ax.set_theta_zero_location('E')  # Set the zero angle (East)
    ax.set_thetamin(0)  # Set minimum theta to 0 degrees
    ax.set_thetamax(180)  # Set maximum theta to 180 degrees

    # Set labels for the radial and angular axes
    ax.set_xlabel('Angular Axis - (Degrees)\nAngle of Incidence of Sensor on Obstacle')  # You can use this to label the bottom of the plot
    ax.set_rlabel_position(0)  # Position of radial labels (135°)
    ax.set_ylabel('Radial Axis - (cm)\nObstacle Distance From Robot', labelpad=22)  # Set the label for the radial axis

    # Define the distance ticks based on your data
    distance_ticks = distances[1::1]  # Adjust the step as needed for your data
    ax.set_rgrids(distance_ticks, angle=135)  # Place the distance labels at 135 degrees

    # Adding color bar and labels
    cbar = fig.colorbar(cax, ax=ax, orientation='vertical')
    cbar.set_label('Error (cm)')

    ax.set_title(title, va='bottom')

    
    plt.savefig(f'{filename}.pdf', format='pdf', dpi=300)
    plt.show()


def main():
    folder_path = '.'
    data = aggregate_data(folder_path)
    for distance in data:
        plot_bar_chart(data[distance], distance)
    
    avg_errors, max_errors = calculate_errors(data)
    
    
    plot_heatmap(avg_errors, 'Average Absolute Error Heatmap')
    plot_polar_heatmap(avg_errors, '5_AVG_ERR','Avergae Absolute Error of the 5 Sensor Readings.')
    plot_heatmap(max_errors, 'Maximum Absolute Error Heatmap')
    plot_polar_heatmap(max_errors, '5_MAX_ERR', 'Maximum Absolute Error of the 5 Sensor Readings.')
    
    avg_errors, max_errors = calculate_errors(data)
    
    avg_errors, max_errors = calculate_errors(data, True)
    plot_heatmap(avg_errors, 'Average Absolute Error Heatmap Below 150')
    plot_polar_heatmap(avg_errors, '5_AVG_ERR_FILTER', 'Avergae Absolute Error of the 5 Sensor Readings\nAfter Applying a Threshold Value of 150cm', 100)
    plot_heatmap(max_errors, 'Maximum Absolute Error Heatmap Below 150')
    plot_polar_heatmap(max_errors, '5_MAX_ERR_FILTER', 'Maximum Absolute Error of the 5 Sensor Readings\nAfter Applying a Threshold Value of 150cm', 100)
    
    
    

if __name__ == '__main__':
    main()
