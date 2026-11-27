# Additional torque on top of Diana's internal controller (including gravity).
# A fresh command is required continuously; duration is capped by the driver.
std_msgs/Header header
float64[7] torque
float64 duration
