from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

root = ET.parse('robot.xml').getroot()
root.insert(1, ET.Element('option', timestep='0.001', integrator='implicitfast'))
ET.SubElement(ET.SubElement(root, 'contact'), 'exclude', body1='base_link', body2='waist_link')
act = root.find('actuator')
drives = {a.get('joint'): a for a in act}
act[:] = []
for joint, limits, gains in zip(root.iter('joint'), [(-135,135),(-45,90),(-90,90),(-90,90)],
                                [(8,.25),(140,6),(55,1.7),(10,.22)], strict=True):
    span = ' '.join(map(str, np.radians(limits).tolist()))
    joint.set('range', span)
    drive = drives[joint.get('name')]
    drive.attrib.update(kp=str(gains[0]), kv=str(gains[1]), ctrllimited='true', ctrlrange=span)
    act.append(drive)
ET.indent(root)
ET.ElementTree(root).write('stable.xml', encoding='utf-8', xml_declaration=True)
