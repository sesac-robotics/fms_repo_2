source /opt/ros/jazzy/setup.bash
source /home/pinky/mate1/install/setup.bash
export PYTHONDONTWRITEBYTECODE=1 ROS_DOMAIN_ID=11 PYTHONPATH=/home/pinky/pf-v2-controller-1207:$PYTHONPATH
python3 /home/pinky/pf-v2-controller-1207/pi_left_start_check.py && python3 /home/pinky/pf-v2-controller-1207/marker-left-v2/start.py
