import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/irem/Desktop/Otonom-Driving-Car-main/install/eo_sim'
