import ast,importlib.util,pathlib,sys
root=pathlib.Path('/tmp/fms-dev/v2-controller-w3')
for p in (root/'controller').glob('*.py'):ast.parse(p.read_text())
sys.path.insert(0,str(root))
sys.path.insert(0,str(root/'Servers/AI'))
sys.path.insert(0,str(root/'controller'))
import local_follow
print('pure import OK')
print('rclpy',importlib.util.find_spec('rclpy'))
