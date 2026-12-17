"""Visual-only scene settings and cameras."""
import xml.etree.ElementTree as ET
from .trajectory import POINTS


def rgba(hexcode):
    return ' '.join(str(c/255) for c in bytes.fromhex(hexcode))+' 1'


def style(xml):
    visual = ET.SubElement(xml.getroot(),'visual')
    ET.SubElement(visual,'global',offwidth='1920',offheight='1440',fovy='32')
    ET.SubElement(visual,'quality',shadowsize='4096',offsamples='4')
    ET.SubElement(visual,'headlight',ambient='.44 .44 .44',diffuse='.32 .32 .32',specular='.24 .24 .24')
    world = xml.find('worldbody')
    for i,geom in enumerate(world.findall(".//geom[@group='2']")):
        geom.set('rgba',rgba('30363D' if i%2==0 else 'B7C1CC'))
    ET.SubElement(world,'geom',type='plane',size='0 0 .01',contype='0',conaffinity='0',
                  rgba=rgba('E3E7EB'))
    ET.SubElement(world,'light',pos='1 -.6 1.6',dir='-.5 .25 -1',type='directional',
                  diffuse='.48 .48 .48',specular='.25 .25 .25')
    for p in POINTS[:2].tolist()+POINTS[3:5].tolist():
        ET.SubElement(world,'site',pos=' '.join(map(str,p)),group='4',size='.008',rgba=rgba('E6A23C'))
    for i in (0,2,3):
        ET.SubElement(world,'site',type='capsule',fromto=' '.join(map(str,POINTS[i:i+2].flatten())),
                      group='4',size='.003',rgba=rgba('23A69A'))
