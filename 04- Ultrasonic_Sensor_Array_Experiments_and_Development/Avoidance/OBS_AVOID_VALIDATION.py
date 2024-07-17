# -*- coding: utf-8 -*-
"""
Created on Thu Apr 18 16:56:19 2024

@author: Thomas
"""
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import seaborn as sns
from matplotlib.patches import Circle
import cv2
import matplotlib.pyplot as plt
#%%
file_path = 'PLOTTING_DATA.csv'  
df = pd.read_csv(file_path, skiprows=1)
df.columns = ['OBS1TX',
              'OBS1TY',
              'OBS2TX',
              'OBS2TY',
              'OBS3TX',
              'OBS3TY',
              'OBS4TX',
              'OBS4TY',
              'RVRX',
              'RVRY']

obstacles = {f'OBS{i}': (df[f'OBS{i}TY'].mean(), df[f'OBS{i}TX'].mean()) for i in range(1, 5)}
rvr_tx_ty = df[['RVRX', 'RVRY']]

#%%

D = 350

plt.figure(figsize=(8, 6))
ax=sns.kdeplot(x=rvr_tx_ty['RVRY'], y=rvr_tx_ty['RVRX'], cmap='Oranges', shade=True, bw_adjust=0.2)
plt.title('2D Heatmap of Area Visitation')
plt.xlabel('X Position (mm)')
plt.ylabel('Y Position (mm)')

# Loop through the obstacles and draw them
for obs, (x, y) in obstacles.items():
    # Plot the obstacle location
    plt.plot(x, y, color='black', marker='+', markersize=4)  
    # Create a circle around the obstacle
    circle = Circle((x, y), D/2, color='red', fill=False)  
    ax.add_patch(circle)



plt.axis('equal')
plt.ylim(-1600, 2500)
plt.xlim
plt.grid(True)
plt.show()

#%%


buffer = 300

plt.figure(figsize=(8, 6))

plt.plot(rvr_tx_ty['RVRY'], rvr_tx_ty['RVRX'], color = 'orange', marker='o', markersize=0.01, linestyle='-', linewidth=0.5)

ax = plt.gca()

# Loop through the obstacles and draw them
for obs, (x, y) in obstacles.items():
    # Plot the obstacle location
    plt.plot(x, y, color='black', marker='+', markersize=8)  
    # Create a circle around the obstacle
    circle = Circle((x, y), buffer, color='red', fill=False)  
    ax.add_patch(circle)

plt.title('Total Path Travelled by ULTRA_RVR')
plt.xlabel('X Position (mm)')
plt.ylabel('Y Position (mm)')
plt.grid(True)
plt.axis('equal')
plt.xlim(3000, -2500)
plt.savefig("TOTAL_PATH.png", dpi=300, transparent=True)
plt.savefig("TOTAL_PATH.pdf", dpi=300)
plt.show()

#%%
def get_points(image_path, scale=0.5):
    points = []
    def click_event(event, x, y, flags, params):
        if event == cv2.EVENT_LBUTTONDOWN:
            cv2.circle(img, (int(x/scale), int(y/scale)), 5, (0, 255, 0), -1, cv2.FILLED)
            points.append((int(x/scale), int(y/scale)))
            cv2.imshow('image', img)

    img = cv2.imread(image_path)
    img = cv2.resize(img, (int(img.shape[1] * scale), int(img.shape[0] * scale)))
    cv2.imshow('image', img)
    cv2.setMouseCallback('image', click_event)
    cv2.waitKey(0)
    cv2.destroyAllWindows()
    return np.array(points, dtype="float32")

# Load images and get points
arena_image_path = 'ARENA.jpg'
plot_image_path = 'TOTAL_PATH.png'

print("Select points on arena image.")
arena_points = get_points(arena_image_path, 0.5)  # Adjust scale as needed
print("Selected arena points:", arena_points)

print("Select points on plot image.")
plot_points = get_points(plot_image_path, 0.5)  # Adjust scale as needed
print("Selected plot points:", plot_points)

# Calculate the homography matrix
H, status = cv2.findHomography(plot_points, arena_points, cv2.RANSAC)

if H is not None:
    arena_image = cv2.imread(arena_image_path)
    plot_image = cv2.imread(plot_image_path)
    transformed_plot = cv2.warpPerspective(plot_image, H, (arena_image.shape[1], arena_image.shape[0]))

    # Removing large white borders by finding the largest contour
    gray = cv2.cvtColor(transformed_plot, cv2.COLOR_BGR2GRAY)
    _, thresh = cv2.threshold(gray, 1, 255, cv2.THRESH_BINARY)
    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if contours:
        cnt = max(contours, key=cv2.contourArea)
        x, y, w, h = cv2.boundingRect(cnt)
        transformed_plot = transformed_plot[y:y+h, x:x+w]

    # Create a masked overlay
    overlay = cv2.addWeighted(arena_image[y:y+h, x:x+w], 0.5, transformed_plot, 0.5, 0)

    # Display the result
    plt.imshow(cv2.cvtColor(overlay, cv2.COLOR_BGR2RGB))
    plt.axis('off')
    plt.savefig("Path_Overlay.pdf",dpi=300)
    plt.savefig("Path_Overlay.png",dpi=300)
    plt.show()
else:
    print("Homography could not be calculated.")

