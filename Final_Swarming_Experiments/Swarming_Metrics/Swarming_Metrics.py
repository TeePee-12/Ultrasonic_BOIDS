#%%
import pandas as pd
import numpy as np
import os
import matplotlib.pyplot as plt
from scipy import stats
import cv2
#%%
def remove_outliers(data, z_thresh=3):
    """
    Remove outliers using z-score.
    Points with a z-score above the threshold are considered outliers and set to NaN.
    """
    z_scores = np.abs(stats.zscore(data, nan_policy='omit'))
    return np.where(z_scores > z_thresh, np.nan, data)

def smooth_positions(data, window=5):
    """
    Apply a moving average to smooth positional data.
    """
    return data.rolling(window=window, min_periods=1).mean()
def create_positions_dataframe(file_path, ignore_green=False):
    # Read the CSV file with the new simplified structure
    df = pd.read_csv(file_path)

    # Define the object names and their respective columns (X, Y)
    object_columns = {
        'BLONDE': ['BLONDE X', 'BLONDE Y'],
        'BLUE': ['BLUE X', 'BLUE Y'],
        'PINK': ['PINK X', 'PINK Y'],
        'RED': ['RED X', 'RED Y']
    }

    # Conditionally include GREEN if not ignored
    if not ignore_green:
        object_columns['GREEN'] = ['GREEN X', 'GREEN Y']

    # Create a new DataFrame to store the structured data
    processed_df = pd.DataFrame(index=df.index)

    # Loop through each object and populate the list with [px, py, vx, vy]
    for obj, cols in object_columns.items():
        # Extract positions for X and Y
        px = df[cols[0]]
        py = df[cols[1]]

        # Remove outliers
        px = pd.Series(remove_outliers(px), index=px.index)
        py = pd.Series(remove_outliers(py), index=py.index)

        # Smooth positions
        px = smooth_positions(px)
        py = smooth_positions(py)

        # Calculate velocity as the difference between the current and the previous 5th position
        vx = (px - px.shift(5)) / 5  # Velocity in X direction
        vy = (py - py.shift(5)) / 5  # Velocity in Y direction

        # Do not fill NaN values, as we need to ignore any rows with NaNs
        # Combine px, py, vx, vy into a list for each object
        processed_df[obj] = df.apply(lambda row, vx_col=vx, vy_col=vy: [
            row[cols[0]],  # px
            row[cols[1]],  # py
            vx_col[row.name],  # vx
            vy_col[row.name]  # vy
        ], axis=1)

    return processed_df



def calculate_swarming_metrics(processed_df, object_columns):
    # Initialize lists to store metrics at each time step
    densities = []
    groupings = []
    orders = []

    epsilon = 1e-6  # Small value to prevent division by zero

    for i, row in processed_df.iterrows():
        # Extract positions and velocities for the current time step
        positions = []
        velocities = []

        for obj in object_columns.keys():
            px, py, vx, vy = row[obj]
            # Only consider valid data, skip any NaN values
            if pd.notna(px) and pd.notna(py) and pd.notna(vx) and pd.notna(vy):
                positions.append((px, py))
                velocities.append((vx, vy))

        # Number of robots with valid data
        n = len(positions)
        if n < 2:  # Skip time step if fewer than 2 robots have data
            densities.append(np.nan)
            groupings.append(np.nan)
            orders.append(np.nan)
            continue

        # 1. Density: n / area of the bounding box
        x_coords, y_coords = zip(*positions)
        xmin, xmax = min(x_coords), max(x_coords)
        ymin, ymax = min(y_coords), max(y_coords)
        width = xmax - xmin
        height = ymax - ymin
        area = max(width * height, epsilon)  # Ensure area is never zero
        density = n / area

        # 2. Grouping: Average separation distance between each robot and the rest of the flock
        separation_distances = []
        for i in range(n):
            distances = [np.linalg.norm(np.array(positions[i]) - np.array(positions[j])) for j in range(n) if i != j]
            separation_distances.append(np.mean(distances))
        grouping = np.mean(separation_distances) if separation_distances else np.nan

        # 3. Order: Magnitude of the mean velocity vector
        mean_velocity = np.mean(velocities, axis=0)
        order = np.linalg.norm(mean_velocity)

        # Append results for this time step
        densities.append(density)
        groupings.append(grouping)
        orders.append(order)

    # Return the metrics as a DataFrame
    metrics_df = pd.DataFrame({
        'Density': densities,
        'Grouping': groupings,
        'Order': orders
    })

    return metrics_df


def smooth_data(series, window=250):
    # Apply a moving average to smooth the Order metric
    return series.rolling(window=window, min_periods=1).mean()


def normalize_metrics(metrics_df):
    # Normalize each column (Density, Grouping, Order) using min-max normalization
    metrics_df_normalized = metrics_df.apply(lambda col: (col - col.min()) / (col.max() - col.min()), axis=0)
    return metrics_df_normalized


def plot_swarming_metrics(metrics_df, file_path):
    plt.figure(figsize=(10, 6))

    # Plot each metric over time
    plt.plot(metrics_df.index, metrics_df['Density'], label='Density', color='blue', marker='o')
    plt.plot(metrics_df.index, metrics_df['Grouping'], label='Grouping', color='green', marker='x')
    plt.plot(metrics_df.index, metrics_df['Order'], label='Order', color='red', marker='s')
    plt.plot(metrics_df.index, metrics_df['Collisions'], label='Collisions', color='purple', marker='^')

    # Adding titles and labels
    plt.title(F'{file_path}\nNormalized and Smoothed Swarming Metrics Over Time')
    plt.xlabel('Time Step')
    plt.ylabel('Normalized Metric Value')

    # Adding grid and legend
    plt.grid(True)
    plt.legend()

    # Show the plot
    plt.show()


def load_obstacle_locations(file_path='Obstacles.csv'):
    # Read the CSV file containing obstacle data
    df = pd.read_csv(file_path)

    # Assuming there are 4 obstacles, each with X and Y columns
    obstacle_columns = {
        'Obstacle1': ['OBS1 X', 'OBS1 Y'],
        'Obstacle2': ['OBS2 X', 'OBS2 Y'],
        'Obstacle3': ['OBS3 X', 'OBS3 Y'],
        'Obstacle4': ['OBS4 X', 'OBS4 Y']
    }

    obstacle_locations = {}
    for obstacle, cols in obstacle_columns.items():
        # Calculate the average X and Y coordinates
        avg_x = df[cols[0]].mean()
        avg_y = df[cols[1]].mean()
        obstacle_locations[obstacle] = (avg_x, avg_y)

    return obstacle_locations


def calculate_collisions(processed_df, object_columns, obstacle_locations, collision_radius=250):
    collisions = []

    for i, row in processed_df.iterrows():
        collision_detected = 0  # Default to no collision at this timestep

        # Check each object's position
        for obj, cols in object_columns.items():
            px, py, vx, vy = row[obj]

            # Check if the object is within the radius of any obstacle
            for obstacle, (ox, oy) in obstacle_locations.items():
                distance = np.linalg.norm(np.array([px, py]) - np.array([ox, oy]))
                if distance <= collision_radius:
                    collision_detected = 1
                    break  # If any collision is detected, no need to check further obstacles

        collisions.append(collision_detected)

    return collisions


def generate(file_path, smooth_order, smooth_grouping, smooth_density, trim_start, crop_length=6000, ignore_green=False):
    print(file_path)
    # Pass the ignore_green flag to the create_positions_dataframe function
    processed_df = create_positions_dataframe(file_path, ignore_green=ignore_green)
    object_columns = {
        'BLONDE': ['BLONDE X', 'BLONDE Y'],
        'BLUE': ['BLUE X', 'BLUE Y'],
        'PINK': ['PINK X', 'PINK Y'],
        'RED': ['RED X', 'RED Y']
    }

    # Conditionally include GREEN if not ignored
    if not ignore_green:
        object_columns['GREEN'] = ['GREEN X', 'GREEN Y']

    obstacle_locations = load_obstacle_locations()

    # Calculate collisions

    # Set collisions to zero for Trial 2 and Trial 5
    if file_path in ['Trial2_No_Obs.csv', 'Trial5_No_Obs.csv']:
        collisions = [0] * len(processed_df)  # Return a list of zeros with the same length as the DataFrame
    else:
        collisions = calculate_collisions(processed_df, object_columns, obstacle_locations)

    metrics_df = calculate_swarming_metrics(processed_df, object_columns)
    metrics_df['Order'] = smooth_data(metrics_df['Order'], smooth_order)
    metrics_df['Grouping'] = smooth_data(metrics_df['Grouping'], smooth_grouping)
    metrics_df['Density'] = smooth_data(metrics_df['Density'], smooth_density)
    metrics_df['Collisions'] = pd.Series(collisions)

    trim_end = trim_start + crop_length
    trimmed_metrics_df = metrics_df.iloc[trim_start:trim_end]
    metrics_df_normalized = normalize_metrics(trimmed_metrics_df)
    trimmed_metrics_df = trimmed_metrics_df.reset_index(drop=True)
    plot_swarming_metrics(metrics_df_normalized, file_path)
    #plot_positions_and_obstacles(processed_df[trim_start:trim_end], obstacle_locations, file_path, ignore_green)
    if not ignore_green:
        plot_positions_and_obstacles_intervals(processed_df[trim_start:trim_end], obstacle_locations, file_path)
    print(metrics_df)
    return trimmed_metrics_df, metrics_df, processed_df


def plot_positions_and_obstacles(processed_df, obstacle_locations, file_path, ignore_green=False):
    plt.figure(figsize=(8, 8))

    object_colors = {
        'BLONDE': 'gold',
        'BLUE': 'blue',
        'PINK': 'pink',
        'RED': 'red'
    }

    # Conditionally include GREEN if not ignored
    if not ignore_green:
        object_colors['GREEN'] = 'green'

    # Plot each object's trajectory in the specified time range
    for obj in processed_df.columns:
        positions = np.array([pos[:2] for pos in processed_df[obj]])  # Extract X, Y positions
        velocities = np.array([pos[2:] for pos in processed_df[obj]])  # Extract VX, VY velocities

        color = object_colors.get(obj, 'black')  # Default to black if object is not in the color dict

        # Plot the positions (trajectories)
        plt.plot(positions[:, 0], positions[:, 1], label=obj, color=color)

        # Add velocity arrows every 100th point, adjust the scale to make arrows visible
        for i in range(0, len(positions), 100):
            plt.quiver(positions[i, 0], positions[i, 1], velocities[i, 0], velocities[i, 1], color=color)

    # Plot the obstacle locations as red X's
    for obstacle, (ox, oy) in obstacle_locations.items():
        plt.scatter(ox, oy, color='black', marker='x', s=200, label=obstacle)

    file_name = os.path.splitext(file_path)[0]  # Strips the .csv extension
    plt.title(f'Robot Positions and Obstacles for {file_name}')
    plt.xlabel('X Position')
    plt.ylabel('Y Position')
    plt.xlim(-2500, 5000)  # Limit x-axis
    plt.ylim(-2500, 5000)  # Limit y-axis
    plt.legend()
    plt.grid(True)
    plt.savefig(f'{file_name}.pdf')
    plt.show()


def plot_positions_and_obstacles_intervals(processed_df, obstacle_locations, file_path, fps=5, plot_length=150):
    # Ensure output directory exists
    output_dir = os.path.join(os.path.dirname(file_path), "behaviour_graphs")
    os.makedirs(output_dir, exist_ok=True)

    total_data_points = len(processed_df)

    object_colors = {
        'BLONDE': 'gold',
        'BLUE': 'blue',
        'PINK': 'pink',
        'RED': 'red'
    }

    image_paths = []

    # Loop through the DataFrame with specified plot length
    for start_idx in range(0, total_data_points, (plot_length // 2)):
        stop_idx = min(start_idx + plot_length, total_data_points)  # Ensure we don't go out of bounds

        # Subset the DataFrame for the current interval
        interval_df = processed_df.iloc[start_idx:stop_idx]

        # Create the plot
        plt.figure(figsize=(8, 8))

        # Plot each object's trajectory in the specified time range
        for obj in interval_df.columns:
            positions = np.array([pos[:2] for pos in interval_df[obj]])  # Extract X, Y positions
            velocities = np.array([pos[2:] for pos in interval_df[obj]])  # Extract VX, VY velocities

            color = object_colors.get(obj, 'black')  # Default to black if object is not in the color dict

            # Plot the positions (trajectories)
            plt.plot(positions[:, 0], positions[:, 1], label=obj, color=color)

            # Add velocity arrows every 100th point, using the same color for arrows
            for i in range(0, len(positions), 50):
                plt.quiver(positions[i, 0], positions[i, 1], velocities[i, 0], velocities[i, 1], color=color)

        # Plot the obstacle locations as red X's
        for obstacle, (ox, oy) in obstacle_locations.items():
            plt.scatter(ox, oy, color='black', marker='x', s=200, label=obstacle)

        # Generate the filename with start and stop indices
        file_name = os.path.splitext(os.path.basename(file_path))[0]
        output_file = f'{file_name}_{start_idx}_{stop_idx}.png'

        # Save the plot to the specified directory
        output_path = os.path.join(output_dir, output_file)
        plt.title(f'Robot Positions and Obstacles for {file_name} (Index {start_idx}-{stop_idx})')
        plt.xlabel('X Position')
        plt.ylabel('Y Position')
        plt.xlim(-2500, 5000)  # Limit x-axis
        plt.ylim(-2500, 5000)  # Limit y-axis
        plt.legend()
        plt.grid(True)
        plt.savefig(output_path)
        plt.close()  # Close the figure to save memory

        # Append the saved image path to the list
        image_paths.append(output_path)

    # Combine the images into a video at the specified fps
    video_output_path = os.path.join(output_dir, f'{file_name}_video.mp4')
    create_video_from_images(image_paths, video_output_path, fps=fps)

    print(f"All plots saved in directory: {output_dir}")
    print(f"Video created at: {video_output_path}")


def create_video_from_images(image_paths, output_video_path, fps=5):
    # Read the first image to get the dimensions
    first_image = cv2.imread(image_paths[0])
    height, width, layers = first_image.shape

    # Initialize the video writer
    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    video = cv2.VideoWriter(output_video_path, fourcc, fps, (width, height))

    # Write each image to the video
    for image_path in image_paths:
        img = cv2.imread(image_path)
        video.write(img)

    # Release the video writer
    video.release()



def plot_metric_across_trials(all_metrics, metric_name):

    # Time Plot
    plt.figure(figsize=(10, 6))

    for trial_name, series in all_metrics.items():
        plt.plot(series.index, series, label=trial_name)  # Time plot for each trial

    plt.title(f'{metric_name} Across All Trials')
    plt.xlabel('Time Step')
    plt.ylabel('Normalized Metric Value')
    plt.legend()
    plt.grid(True)
    plt.savefig(f'{metric_name}_time.pdf')
    plt.show()

    # Bar Chart with Averages and 95% CI
    plot_bar_chart_with_ci(all_metrics, metric_name)


def plot_bar_chart_with_ci(all_metrics, metric_name):

    # Define color mappings for specific metrics
    color_map = {
        'Grouping': 'C0',
        'Density': 'C1',
        'Order': 'C2',
        'Collisions': 'C3'
    }

    # Choose color based on the metric_name
    color = color_map.get(metric_name, 'black')  # Default to black if metric_name not found

    trial_names = list(all_metrics.keys())
    means, ci_lower, ci_upper = [], [], []

    for trial, series in all_metrics.items():
        mean_val = np.mean(series)
        ci_val = 1.96 * (np.std(series) / np.sqrt(len(series)))  # 95% Confidence Interval

        means.append(mean_val)
        ci_lower.append(mean_val - ci_val)
        ci_upper.append(mean_val + ci_val)

    means = np.array(means)
    ci_lower = np.array(ci_lower)
    ci_upper = np.array(ci_upper)

    # Normalize means and CI
    means_norm = (means - means.min()) / (means.max() - means.min())
    ci_lower_norm = (ci_lower - means.min()) / (means.max() - means.min())
    ci_upper_norm = (ci_upper - means.min()) / (means.max() - means.min())

    # Create Bar Chart with 95% CI
    plt.figure(figsize=(10, 5))
    bar_width = 0.6
    plt.bar(trial_names, means_norm, yerr=[means_norm - ci_lower_norm, ci_upper_norm - means_norm],
            capsize=5, color=color, alpha=0.7, label=metric_name)

    plt.title(f'{metric_name} Averages and 95% Confidence Intervals')
    plt.ylabel('Normalized Average Value')
    plt.xticks(rotation=45, ha='right')
    plt.tight_layout()
    plt.savefig(f'{metric_name}_bar.pdf')
    plt.show()


def normalize_data(values):
    """
    Min-Max normalize a list of values.
    Returns normalized values and the original min and max for scaling the CIs or variance.
    """
    min_val = min(values)
    max_val = max(values)
    return [(val - min_val) / (max_val - min_val) for val in values], min_val, max_val


def scale_values(values, min_val, max_val):
    """
    Scales values (e.g., CI or variance) based on the normalization factor used for the corresponding mean values.
    """
    return [(val / (max_val - min_val)) for val in values]


def calculate_mean_ci_variance(metrics_df):
    """
    Calculates the mean, 95% confidence interval, and variance for each metric.
    """
    means = metrics_df.mean()
    ci = stats.sem(metrics_df, axis=0) * 1.96  # 95% confidence interval for each column (axis=0)
    ci = pd.Series(ci, index=metrics_df.columns)  # Convert to a Pandas Series with proper column labels
    variance = metrics_df.var()  # Variance for each metric
    return means, ci, variance


def plot_bar_chart(all_metrics):
    """
    Plots a bar chart for the average Grouping, Density, Order, and sum of Collisions metrics
    for each trial, with error bars representing either 95% confidence intervals or variance.
    Additionally, generates separate bar charts for each individual metric across all trials.
    """
    # Initialize lists to hold the mean, CI, and variance data for each trial
    trials = list(all_metrics.keys())
    group_means, density_means, order_means, collisions_sums = [], [], [], []
    group_ci, density_ci, order_ci = [], [], []

    for trial, metrics_df in all_metrics.items():
        means, ci, variance = calculate_mean_ci_variance(metrics_df)

        group_means.append(means['Grouping'])
        density_means.append(means['Density'])
        order_means.append(means['Order'])

        group_ci.append(ci['Grouping'])
        density_ci.append(ci['Density'])
        order_ci.append(ci['Order'])

        # Sum of collisions (instead of mean)
        collisions_sums.append(metrics_df['Collisions'].sum())

    # Normalize the collisions across trials
    collisions_sums_normalized, collisions_min, collisions_max = normalize_data(collisions_sums)

    # Normalize the means for each metric across all trials
    group_means_normalized, group_min, group_max = normalize_data(group_means)
    density_means_normalized, density_min, density_max = normalize_data(density_means)
    order_means_normalized, order_min, order_max = normalize_data(order_means)

    # Normalize the confidence intervals based on the same scaling used for the means
    group_ci_normalized = scale_values(group_ci, group_min, group_max)
    density_ci_normalized = scale_values(density_ci, density_min, density_max)
    order_ci_normalized = scale_values(order_ci, order_min, order_max)

    # Define the bar width and the spacing between groups of bars
    bar_width = 0.2  # Width of each individual bar
    group_width = bar_width * 4  # Total width of one group of bars (for each trial)
    trial_indices = np.arange(len(trials))  # Number of trials

    # Offset each set of bars within a group
    index_grouping = trial_indices - group_width / 2 + bar_width * 0.5
    index_density = trial_indices - group_width / 2 + bar_width * 1.5
    index_order = trial_indices - group_width / 2 + bar_width * 2.5
    index_collisions = trial_indices - group_width / 2 + bar_width * 3.5

    # Combined bar chart for all metrics
    plt.figure(figsize=(10, 5))

    # Plot Grouping, Density, and Order with normalized CIs
    plt.bar(index_grouping, group_means_normalized, width=bar_width, yerr=group_ci_normalized, label='Grouping',
            capsize=5)
    plt.bar(index_density, density_means_normalized, width=bar_width, yerr=density_ci_normalized, label='Density',
            capsize=5)
    plt.bar(index_order, order_means_normalized, width=bar_width, yerr=order_ci_normalized, label='Order', capsize=5)

    # Plot normalized sum of collisions
    plt.bar(index_collisions, collisions_sums_normalized, width=bar_width, label='Collisions')

    # Add labels and title
    plt.ylabel('Normalized Metric Value')
    plt.title('Normalized Grouping, Density, Order, and Collisions Across Trials')

    # Add trial names as x-tick labels
    plt.xticks(trial_indices, trials, rotation=45, ha='right')

    # Add legend
    plt.legend()

    # Display the plot
    plt.tight_layout()
    plt.savefig('Final_Metrics.pdf')
    plt.show()

    # Separate bar charts for each metric
    plot_single_metric_bar_chart(trial_indices, trials, group_means_normalized, group_ci_normalized, 'Grouping')
    plot_single_metric_bar_chart(trial_indices, trials, density_means_normalized, density_ci_normalized, 'Density')
    plot_single_metric_bar_chart(trial_indices, trials, order_means_normalized, order_ci_normalized, 'Order')
    plot_single_metric_bar_chart(trial_indices, trials, collisions_sums_normalized, None, 'Collisions')


def plot_single_metric_bar_chart(trial_indices, trials, means_normalized, ci_normalized, metric_name):
    """
    Plots a bar chart for a single metric across all trials with error bars (CIs).
    """

    color_map = {
        'Grouping': 'C0',
        'Density': 'C1',
        'Order': 'C2',
        'Collisions': 'C3'
    }
    # Choose color based on the metric_name
    color = color_map.get(metric_name, 'black')  # Default to black if metric_name not found

    plt.figure(figsize=(10, 5))

    # Plot the metric with normalized CIs if provided
    if ci_normalized is not None:
        plt.bar(trial_indices, means_normalized, width=0.6, yerr=ci_normalized, label=metric_name, color=color, capsize=5)
    else:
        plt.bar(trial_indices, means_normalized, width=0.6, label=metric_name)

    # Add labels and title
    plt.ylabel('Normalized Metric Value')
    plt.title(f'Normalized {metric_name} Across Trials')

    # Add trial names as x-tick labels
    plt.xticks(trial_indices, trials, rotation=45, ha='right')

    # Display the plot
    plt.tight_layout()
    plt.title(f'{metric_name} Averages and 95% Confidence Intervals')
    plt.ylabel('Normalized Average Value')
    plt.xticks(rotation=45, ha='right')
    plt.tight_layout()
    plt.savefig(f'{metric_name}_bar.pdf')
    plt.show()

def plot_single_positions_and_obstacles(processed_df, obstacle_locations,  title, filename):

    object_colors = {
        'BLONDE': 'gold',
        'BLUE': 'blue',
        'PINK': 'pink',
        'GREEN': 'green',
        'RED': 'red'
    }

    # Create the plot
    plt.figure(figsize=(7, 7))

    # Plot each object's trajectory in the specified time range
    for obj in processed_df.columns:
        positions = np.array([pos[:2] for pos in processed_df[obj]])  # Extract X, Y positions
        velocities = np.array([pos[2:] for pos in processed_df[obj]])  # Extract VX, VY velocities

        color = object_colors.get(obj, 'black')  # Default to black if object is not in the color dict

        # Plot the positions (trajectories)
        plt.plot(positions[:, 0], positions[:, 1], label=obj, color=color)

        # Add velocity arrows every 100th point, using the same color for arrows
        for i in range(0, len(positions), 200):
            plt.quiver(positions[i, 0], positions[i, 1], velocities[i, 0], velocities[i, 1], color=color)

    # Plot the obstacle locations as red X's
    for obstacle, (ox, oy) in obstacle_locations.items():
        plt.scatter(ox, oy, color='black', marker='x', s=200, label=obstacle)

    # Generate the filename

    # Save the plot to the specified directory
    plt.title(f'{title}')
    plt.xlim(-2000, 4000)  # Limit x-axis
    plt.ylim(-2000, 4000)  # Limit y-axis
    plt.grid(True)
    plt.xlabel('X Position [mm]')
    plt.ylabel('Y Position [mm]')
    plt.legend()
    plt.savefig(f'{filename}.pdf')
    plt.savefig(f'{filename}.png')
    plt.show()  # Close the figure to save memory

    print(f"Single plot saved at: {title}")

#%%

# Example of loading data and running the analysis
metrics_1, original_1, processed_1 = generate('Trial1.csv', 1000, 500, 100, 000, 6000, True)
metrics_2, original_2, processed_2 = generate('Trial2_No_Obs.csv', 2000, 500, 100, 28000, 6000, True)
metrics_3, original_3, processed_3 = generate('Trial3.csv', 2000, 500, 100, 11000, 6000, False)
metrics_4, original_4, processed_4 = generate('Trial4.csv', 2000, 100, 500, 1000, 6000, True)
metrics_5, original_5, processed_5 = generate('Trial5_No_Obs.csv', 2000, 500, 100, 10000, 6000, True)
metrics_6, original_6, processed_6 = generate('Trial6.csv', 2000, 500, 100, 35000, 6000, True)
metrics_7, original_7, processed_7 = generate('Trial7.csv', 2000, 500, 100, 500, 6000, False)
metrics_8, original_8, processed_8 = generate('Trial8.csv', 2000, 500, 100, 39000, 6000, False)
metrics_9, original_9, processed_9 = generate('Trial9.csv', 2000, 500, 100, 10000, 6000, True)

# Collect metrics across trials
all_metrics = {
    'Trial 1': metrics_1,
    'Trial 2\nNo Obstacles': metrics_2,
    'Trial 3': metrics_3,
    'Trial 4': metrics_4,
    'Trial 5\nNo Obstacles': metrics_5,
    'Trial 6': metrics_6,
    'Trial 7': metrics_7,
    'Trial 8': metrics_8,
    'Trial 9': metrics_9
}

# Split metrics into sets for Density, Grouping, and Order
density_metrics = {trial: df['Density'] for trial, df in all_metrics.items()}
grouping_metrics = {trial: df['Grouping'] for trial, df in all_metrics.items()}
order_metrics = {trial: df['Order'] for trial, df in all_metrics.items()}

# Normalize each metric across all trials
density_metrics_normalized = {trial: (df - df.min()) / (df.max() - df.min()) for trial, df in density_metrics.items()}
grouping_metrics_normalized = {trial: (df - df.min()) / (df.max() - df.min()) for trial, df in grouping_metrics.items()}
order_metrics_normalized = {trial: (df - df.min()) / (df.max() - df.min()) for trial, df in order_metrics.items()}
collisions_normalized = {trial: (df['Collisions'] - df['Collisions'].min()) / (df['Collisions'].max() - df['Collisions'].min()) for trial, df in all_metrics.items()}

# Plot bar chart including collisions
plot_bar_chart(all_metrics)

obstacle_locations = load_obstacle_locations()

#%%
df_s1 = processed_3[11500:12700]
df_s2 = processed_3[13100:15000]
df_s3 = processed_3[15100:16500]
plot_single_positions_and_obstacles(df_s1, obstacle_locations, '(a) Green Approaches Obstacle While Swarming', 'S1')
plot_single_positions_and_obstacles(df_s2, obstacle_locations, '(b) Green Avoids Obstacle\nMomentarily Trapped Between Swaraming and Obstacle Avoidance.', 'S2')
plot_single_positions_and_obstacles(df_s3, obstacle_locations, '(c) Green Moves to Re-join Swarm.', 'S3')
