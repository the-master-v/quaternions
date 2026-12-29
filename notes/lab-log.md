# Conversions & Sanity Checks
- ZYX Euler angles follow a right-handed rotation sequence
- quaternions require strict unit-norm normalization to prevent drift
- conversions can lose precision during repeated operations near gimbal angles

# Gimbal Lock Demo
- sweeping pitch near ninety degrees causes roll and yaw axes to collapse, indicating a loss of a degree of freedom
- unit quaternions and three by three matrices maintain smooth rotation without singularity
- Refer to the saved figure gimbal_lock.png