import pathlib,subprocess,hashlib
for p in pathlib.Path('/home/pinky/pinky_pro').rglob('dynamixel_driver.py'):
 print('DRIVER',p,hashlib.sha256(p.read_bytes()).hexdigest());print(p.read_text())
for p in pathlib.Path('/home/pinky/pinky_pro/install').rglob('bringup.py'):
 print('BRINGUP',p,hashlib.sha256(p.read_bytes()).hexdigest());print(p.read_text()[:4600])
