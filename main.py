
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, TextBox, Button, RadioButtons
from matplotlib.patches import Circle
import csv
# Link lengths
L1 = 5
L2 = 4

# Initial angles
theta1 = 45
theta2 = 30


# Forward kinematics
def calculate_position(a1, a2):

    t1 = np.radians(a1)
    t2 = np.radians(a2)

    x1 = L1 * np.cos(t1)
    y1 = L1 * np.sin(t1)

    x2 = x1 + L2 * np.cos(t1 + t2)
    y2 = y1 + L2 * np.sin(t1 + t2)

    return x1, y1, x2, y2


# Inverse kinematics

def inverse_kinematics(x, y, elbow="down"):

    distance_squared = x**2 + y**2

    cos_theta2 = (
        distance_squared - L1**2 - L2**2
    ) / (2 * L1 * L2)

    if cos_theta2 < -1 or cos_theta2 > 1:
        return None

    cos_theta2 = np.clip(cos_theta2, -1, 1)

    if elbow == "up":
        theta2_rad = -np.arccos(cos_theta2)
    else:
        theta2_rad = np.arccos(cos_theta2)

    theta1_rad = (
        np.arctan2(y, x)
        - np.arctan2(
            L2 * np.sin(theta2_rad),
            L1 + L2 * np.cos(theta2_rad)
        )
    )

    return np.degrees(theta1_rad), np.degrees(theta2_rad)



# Create figure
fig, ax = plt.subplots(figsize=(9, 8))
plt.subplots_adjust(bottom=0.36)

# Initial position
x1, y1, x2, y2 = calculate_position(theta1, theta2)

# Draw robotic arm
arm, = ax.plot(
    [0, x1, x2],
    [0, y1, y2],
    'o-', linewidth=4, markersize=8
)

# End effector
end_point, = ax.plot(
    [x2], [y2], 'ro', markersize=10
)

# Target marker
target_point, = ax.plot(
    [], [], 'gx', markersize=12, markeredgewidth=3
)

# Coordinate display
coordinates = ax.text(
    0.03, 0.95, '',
    transform=ax.transAxes,
    fontsize=11,
    verticalalignment='top'
)

# Plot settings
ax.set_xlim(-10, 10)
ax.set_ylim(-10, 10)
ax.set_aspect('equal')
# End-effector movement trail
trail_x = []
trail_y = []

trail, = ax.plot(
    [],
    [],
    'r--',
    linewidth=1,
    alpha=0.7,
    label='End-effector path'
)
# Robotic arm workspace boundaries
outer_workspace = Circle(
    (0, 0), L1 + L2,
    fill=False,
    linestyle='--',
    linewidth=1.5
)

inner_workspace = Circle(
    (0, 0), abs(L1 - L2),
    fill=False,
    linestyle=':',
    linewidth=1.5
)

ax.add_patch(outer_workspace)
ax.add_patch(inner_workspace)
# Shade the reachable workspace
from matplotlib.patches import Wedge

workspace_area = Wedge(
    (0, 0),
    L1 + L2,
    0,
    360,
    width=L1 + L2 - abs(L1 - L2),
    alpha=0.08
)

ax.add_patch(workspace_area)
ax.grid(True)
ax.set_xlabel("X Position")
ax.set_ylabel("Y Position")
ax.set_title("Two-Link Robotic Arm - FK and IK")

# Joint sliders
ax_s1 = plt.axes([0.20, 0.25, 0.65, 0.03])
ax_s2 = plt.axes([0.20, 0.19, 0.65, 0.03])

slider1 = Slider(
    ax_s1, 'Joint 1',
    -180, 180, valinit=theta1
)

slider2 = Slider(
    ax_s2, 'Joint 2',
    -180, 180, valinit=theta2
)

# Target coordinate input
ax_x = plt.axes([0.16, 0.09, 0.20, 0.05])
ax_y = plt.axes([0.48, 0.09, 0.20, 0.05])

text_x = TextBox(ax_x, 'Target X: ')
text_y = TextBox(ax_y, 'Target Y: ')

# Move button
ax_button = plt.axes([0.75, 0.09, 0.15, 0.05])
move_button = Button(ax_button, 'Move Arm')
# Reset button
ax_reset = plt.axes([0.75, 0.16, 0.15, 0.05])
reset_button = Button(ax_reset, 'Reset')
# Save trajectory button
ax_save = plt.axes([0.75, 0.23, 0.15, 0.05])
save_button = Button(ax_save, 'Save Trajectory')
# Clear trail button
ax_clear = plt.axes([0.75, 0.02, 0.15, 0.05])
clear_button = Button(ax_clear, 'Clear Trail')
# Elbow configuration selector
ax_config = plt.axes([0.76, 0.30, 0.18, 0.12])

configuration = RadioButtons(
    ax_config,
    ('down', 'up'),
    active=0
)

# Elbow configuration selector
ax_config = plt.axes([0.76, 0.30, 0.18, 0.12])

configuration = RadioButtons(
    ax_config,
    ('down', 'up'),
    active=0
)


# Status display
status = fig.text(
    0.15, 0.025, '',
    fontsize=10
)


# Update arm display
def update(val):

    a1 = slider1.val
    a2 = slider2.val

    x1, y1, x2, y2 = calculate_position(a1, a2)
    # Record end-effector position
    trail_x.append(x2)
    trail_y.append(y2)

    # Update movement trail
    trail.set_data(trail_x, trail_y)
    arm.set_data(
        [0, x1, x2],
        [0, y1, y2]
    )

    end_point.set_data([x2], [y2])

    coordinates.set_text(
    f"End Effector\n"
    f"X: {x2:.2f}\n"
    f"Y: {y2:.2f}\n"
    f"Joint 1: {a1:.2f}°\n"
    f"Joint 2: {a2:.2f}°"
)

    fig.canvas.draw_idle()


# Connect sliders
slider1.on_changed(update)
slider2.on_changed(update)


# Move arm to target
def move_arm(event):

    try:
        target_x = float(text_x.text)
        target_y = float(text_y.text)
        if not np.isfinite(target_x) or not np.isfinite(target_y):
            status.set_text("Enter finite coordinate values!")
            fig.canvas.draw_idle()
            return

    except ValueError:
        status.set_text("Enter valid numerical coordinates.")
        fig.canvas.draw_idle()
        return
    if not np.isfinite(target_x) or not np.isfinite(target_y):
        status.set_text("Enter finite coordinate values!")
        fig.canvas.draw_idle()
        return
    result = inverse_kinematics(
    target_x,
    target_y,
    configuration.value_selected
)

    if result is None:
        status.set_text("Target unreachable!")
        target_point.set_data([], [])
        fig.canvas.draw_idle()
        return

    angle1, angle2 = result

    # Mark target
    target_point.set_data(
        [target_x], [target_y]
    )

    # Move arm using calculated angles
    slider1.set_val(angle1)
    slider2.set_val(angle2)

    status.set_text(
        f"Target reached | Joint 1: {angle1:.2f}° | "
        f"Joint 2: {angle2:.2f}°"
    )

    fig.canvas.draw_idle()
# Reset both joint angles
def reset_arm(event):
    slider1.set_val(theta1)
    slider2.set_val(theta2)
    # Clear end-effector movement trail
    trail_x.clear()
    trail_y.clear()
    trail.set_data([], [])
    status.set_text("Arm reset to initial position")
    fig.canvas.draw_idle()
# Save end-effector trajectory to CSV
def save_trajectory(event):

    if not trail_x:
        status.set_text("No trajectory data to save!")
        fig.canvas.draw_idle()
        return

    with open("robotic_arm_trajectory.csv", "w", newline="") as file:
        writer = csv.writer(file)

        writer.writerow(["X Coordinate", "Y Coordinate"])

        for x, y in zip(trail_x, trail_y):
            writer.writerow([x, y])

    status.set_text("Trajectory saved successfully!")
    fig.canvas.draw_idle()
# Clear end-effector trail
def clear_trail(event):
    trail_x.clear()
    trail_y.clear()
    trail.set_data([], [])

    status.set_text("Trajectory cleared!")
    fig.canvas.draw_idle()
# Connect button
move_button.on_clicked(move_arm)
reset_button.on_clicked(reset_arm)
save_button.on_clicked(save_trajectory)
clear_button.on_clicked(clear_trail)

# Initial display
update(None)

plt.show()
