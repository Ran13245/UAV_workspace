import matplotlib.pyplot as plt
import re

# Initialize lists to store data
x_velocity = []
y_velocity = []
z_velocity = []
rot_diff = []
pos_diff = []
x_acc = []
y_acc = []
z_acc = []


# Read the data from the text file
with open('log4.txt', 'r') as file:
    for line in file:
        # Use regular expressions to extract data from each line
        match_velocity = re.search(r'current velocity ([-+]?\d*\.\d+), ([-+]?\d*\.\d+), ([-+]?\d*\.\d+)', line)
        match_rot_diff = re.search(r'rot diff ([-+]?\d*\.\d+)', line)
        match_pos_diff = re.search(r'pos diff ([-+]?\d*\.\d+)', line)
        match_acc_bias = re.search(r'acc bias ([-+]?\d*\.\d+), ([-+]?\d*\.\d+), ([-+]?\d*\.\d+)', line)
        match_gyro_bias = re.search(r'gyro bias ([-+]?\d*\.\d+), ([-+]?\d*\.\d+), ([-+]?\d*\.\d+)', line)
        
        # Extract velocity data if available
        if match_velocity:
            x_velocity.append(float(match_velocity.group(1)))
            y_velocity.append(float(match_velocity.group(2)))
            z_velocity.append(float(match_velocity.group(3)))
        # Extract rotation difference data if available
        elif match_rot_diff:
            rot_diff.append(float(match_rot_diff.group(1)))
        # Extract position difference data if available
        elif match_pos_diff:
            pos_diff.append(float(match_pos_diff.group(1)))
        elif match_acc_bias:
            x_acc.append(float(match_acc_bias.group(1)))
            y_acc.append(float(match_acc_bias.group(2)))
            z_acc.append(float(match_acc_bias.group(3)))

# Generate X-axis values (sequential numbers)
num_data_points = min(len(x_velocity), len(rot_diff), len(pos_diff), len(x_acc))
x_axis = range(1, num_data_points + 1)

# Plot the data
plt.figure(figsize=(10, 6))

# Plot velocity data
# plt.plot(x_axis, x_velocity[:num_data_points], label='X Velocity')
# plt.plot(x_axis, y_velocity[:num_data_points], label='Y Velocity')
# plt.plot(x_axis, z_velocity[:num_data_points], label='Z Velocity')

# Plot rotation difference and position difference
# plt.plot(x_axis, rot_diff[:num_data_points], label='Rotation Difference')
# plt.plot(x_axis, pos_diff[:num_data_points], label='Position Difference')

plt.plot(x_axis, x_acc[:num_data_points], label='bias x')
plt.plot(x_axis, y_acc[:num_data_points], label='bias y')
plt.plot(x_axis, z_acc[:num_data_points], label='bias z')


# Set labels and legend
plt.xlabel('Data Point')
plt.ylabel('Value')
plt.title('Data Visualization')
plt.legend()

plt.show()
