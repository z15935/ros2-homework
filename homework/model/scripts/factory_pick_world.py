import sys
import xml.etree.ElementTree as ET

world_file = ET.parse(sys.argv[1])
world = world_file.getroot().find('world')
world.append(ET.fromstring(
    '<plugin name="factory_state" filename="libgazebo_ros_state.so">'
    '<ros><namespace>/gazebo</namespace></ros></plugin>'
))
for model, height in [('factory_pedestal', 0), ('factory_sample', .601)]:
    part = ET.parse(f'scripts/{model}.sdf').getroot().find('model')
    ET.SubElement(part, 'pose').text = f'-7.55 -3 {height} 0 0 0'
    world.append(part)
world.append(ET.fromstring('<plugin name="factory_suction" filename="libfactory_suction.so"><ros><namespace>/factory</namespace></ros></plugin>'))
world_file.write(sys.argv[2])
