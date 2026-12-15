import os
import sys

# test/synthetic.py 와 (빌드 없이 돌릴 때) 패키지 소스를 import 하게 한다 (colcon test 는 패키지 폴더에서 돈다)
HERE = os.path.dirname(__file__)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
