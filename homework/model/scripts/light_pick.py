from pathlib import Path
import sys
import xml.etree.ElementTree as ET

source, output = map(Path, sys.argv[1:])
tree = ET.parse(source)
robot = tree.getroot()
for extension in robot.findall('gazebo'):
    for sensor in extension.findall('sensor'):
        name = sensor.get('name')
        if name == 'kinect2_rgb_sensor':
            extension.remove(sensor)
        if name in ('kinect2_depth_sensor', 'kinect2_qhd_rgb_sensor'):
            sensor.find('update_rate').text = '8'
            image = sensor.find('camera/image')
            image.find('width').text = '320'
            image.find('height').text = '240' if name == 'kinect2_depth_sensor' else '180'
    for plugin in extension.findall('plugin'):
        if plugin.get('name') == 'gazebo_grasp_fix':
            extension.remove(plugin)
tree.write(output, encoding='unicode')
