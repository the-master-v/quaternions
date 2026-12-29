import matplotlib.pyplot as plt
import numpy as np


def rotation_matrix_x(roll):
  c, s = np.cos(roll), np.sin(roll)
  return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rotation_matrix_y(pitch):
  c, s = np.cos(pitch), np.sin(pitch)
  return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rotation_matrix_z(yaw):
  c, s = np.cos(yaw), np.sin(yaw)
  return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def sweep_pitch_gimbal_lock():
  # Pitch angles approaching 90 degrees
  pitch_degrees = [0, 30, 60, 75, 85, 89, 89.9, 90.0]

  angles_list = []

  print(f"{'Pitch (deg)':>12} | {'Dot(Roll, Yaw)':>16} | {'Angle (deg)':>12}")
  print("-" * 46)

  for deg in pitch_degrees:
    pitch = np.radians(deg)

    # In ZYX Euler order:
    # Yaw axis is the fixed global Z axis
    yaw_axis = np.array([0.0, 0.0, 1.0])

    # Roll axis is the local X axis after applying the pitch rotation around Y
    R_y = rotation_matrix_y(pitch)
    roll_axis = R_y @ np.array([1.0, 0.0, 0.0])

    # Measure alignment using the absolute dot product (1.0 = completely collapsed)
    dot_product = np.abs(np.dot(roll_axis, yaw_axis))
    angle_between = np.degrees(np.arccos(np.clip(dot_product, 0.0, 1.0)))
    angles_list.append(angle_between)

    print(f"{deg:12.1f} | {dot_product:16.6f} | {angle_between:12.4f}")

  plt.figure(figsize=(8, 5))
  plt.plot(pitch_degrees, angles_list, marker='o', label='Roll-Yaw Alignment Angle')
  plt.title('Gimbal Lock in Euler ZYX: Pitch Approach to 90°')
  plt.xlabel('Pitch Angle (degrees)')
  plt.ylabel('Angle Between Roll and Yaw Axes (degrees)')
  plt.grid(True)
  plt.legend()
  plt.savefig('results/figures/gimbal_lock.png')
  plt.close()

if __name__ == "__main__":
  sweep_pitch_gimbal_lock()