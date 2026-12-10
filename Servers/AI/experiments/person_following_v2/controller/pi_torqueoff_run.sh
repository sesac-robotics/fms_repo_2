source /opt/ros/jazzy/setup.bash
source /home/pinky/mate1/install/setup.bash
export ROS_DOMAIN_ID=11 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/home/pinky/pf-v2-controller-1207:$PYTHONPATH
python3 /home/pinky/pf-v2-controller-1207/pi_torqueoff_diagnostic.py
