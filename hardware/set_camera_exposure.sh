# Script to set exposure and other parameters for the cameras

# Reset camera parameters to default
v4l2-ctl -d /dev/video0 -c auto_exposure=1
v4l2-ctl -d /dev/video2 -c auto_exposure=1
v4l2-ctl -d /dev/video0 -c brightness=0,contrast=32,saturation=64,hue=0,gamma=100,gain=0,sharpness=3,backlight_compensation=4,white_balance_automatic=0,power_line_frequency=2,white_balance_temperature=4600,exposure_time_absolute=157
v4l2-ctl -d /dev/video2 -c brightness=0,contrast=32,saturation=64,hue=0,gamma=100,gain=0,sharpness=3,backlight_compensation=4,white_balance_automatic=0,power_line_frequency=2,white_balance_temperature=4600,exposure_time_absolute=157

echo "[INFO] Reset complete."

# Set specific parameters for both cameras
v4l2-ctl -d /dev/video0 -c brightness=-10,contrast=40,saturation=60,hue=-3,gamma=100,gain=5,sharpness=7,backlight_compensation=0,white_balance_automatic=0,power_line_frequency=0,white_balance_temperature=3000,exposure_time_absolute=130
v4l2-ctl -d /dev/video2 -c brightness=-10,contrast=40,saturation=60,hue=-3,gamma=100,gain=5,sharpness=7,backlight_compensation=0,white_balance_automatic=0,power_line_frequency=0,white_balance_temperature=3000,exposure_time_absolute=130

# To check the cameras parameters
v4l2-ctl -d /dev/video0 -l
v4l2-ctl -d /dev/video2 -l

echo "[INFO] Camera parameters set."