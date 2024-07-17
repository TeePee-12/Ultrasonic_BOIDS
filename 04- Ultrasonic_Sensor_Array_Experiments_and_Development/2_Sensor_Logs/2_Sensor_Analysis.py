import os
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import cm
from mpl_toolkits.mplot3d import Axes3D
from scipy.interpolate import griddata

def process_file(filepath):
    """ Process a single file to get the average and variance of the readings. """
    df = pd.read_csv(filepath)
    return df.mean(), df.var()

def aggregate_data(folder_path):
    """ Aggregate data by distance and angle. """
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
    """ Plot a bar chart for a given distance with pairs of bars for each angle. """
    angles = sorted(data.keys())
    labels = [f'{angle}°' for angle in angles]  # Label for each pair of bars
    x = np.arange(len(labels)) * 2  # Spacing out pairs of bars
    width = 0.35  # Width of each bar

    fig, ax = plt.subplots(figsize=(8,5))
    ax.grid(True)
    for i, angle in enumerate(angles):
        error_left = np.sqrt(data[angle]['variances'][' Left'])
        error_right = np.sqrt(data[angle]['variances'][' Right'])
        ax.bar(x[i] - width/2, data[angle]['averages'][' Left'], yerr=error_left, width=width, color='orange', label='Left' if i == 0 else "")
        ax.bar(x[i] + width/2, data[angle]['averages'][' Right'], yerr=error_right, width=width, color='purple', label='Right' if i == 0 else "")

    # Set major and minor ticks
    ax.xaxis.set_major_locator(plt.MultipleLocator(1))  # Adjust as needed
    ax.xaxis.set_minor_locator(plt.MultipleLocator(0.5))  # Adjust as needed
    ax.yaxis.set_major_locator(plt.MultipleLocator(100))  # Adjust as needed
    ax.yaxis.set_minor_locator(plt.MultipleLocator(50))  # Adjust as needed

    # Display grid aligned with major and minor ticks
    ax.grid(which='major', linestyle='-', linewidth='0.5', color='gray')  # Major grid
    ax.grid(which='minor', linestyle=':', linewidth='0.5', color='gray')  # Minor grid


    # Custom legend entry for error bars
    error_legend = plt.errorbar([], [], yerr=1, fmt='|', color='black', capsize=10, label='Variance')

    ax.set_xlabel('Angle')
    ax.set_ylabel('Distance (cm)')
    ax.set_title(f'Average Sensor Readings at {distance}cm\n2 Sensor Array')
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylim(1, 1000)
    ax.legend()
    ax.set_yscale('log')
    ax.grid(True)
    
    filename = f'2_sensor_{distance}.pdf'
    plt.savefig(filename, format='pdf', dpi=300)
    plt.show()


def calculate_errors(data, discard=False, threshold=150):
    """ Calculate average and maximum absolute errors for each distance-angle pair.
        Optionally discard readings above a specified threshold. """
    avg_errors = {}
    max_errors = {}

    for distance, angles in data.items():
        for angle, stats in angles.items():
            actual_distance = distance
            avg_left = stats['averages'][' Left']
            avg_right = stats['averages'][' Right']

            # Apply discard threshold
            error_left = np.abs(actual_distance - avg_left) if not discard or avg_left <= threshold else None
            error_right = np.abs(actual_distance - avg_right) if not discard or avg_right <= threshold else None

            valid_errors = [error for error in [error_left, error_right] if error is not None]

            if not valid_errors:  # If all readings are discarded
                continue

            if distance not in avg_errors:
                avg_errors[distance] = {}
                max_errors[distance] = {}

            avg_errors[distance][angle] = np.mean(valid_errors)
            max_errors[distance][angle] = np.max(valid_errors)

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
    
    plot_polar_heatmap(avg_errors, '2_AVG_ERR.pdf','Avergae Absolute Error of the 2 Sensor Readings.')
    plot_polar_heatmap(max_errors, '2_MAX_ERR.pdf','Maximum Absolute Error of the 2 Sensor Readings.')
    
    avg_errors, max_errors = calculate_errors(data, True)
    plot_polar_heatmap(avg_errors, '2_AVG_ERR_FILT.pdf','Avergae Absolute Error of the 2 Sensor Readings\nAfter Applying a Threshold Value of 150cm.')
    plot_polar_heatmap(max_errors, '2_MAX_ERR_FILT.pdf','Maximum Absolute Error of the 2 Sensor Readings\nAfter Applying a Threshold Value of 150cm.')
    

if __name__ == '__main__':
    main()
