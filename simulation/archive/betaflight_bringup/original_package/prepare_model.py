#!/usr/bin/env python3
"""Prepare a separate, motor-inhibited custom world; never change the baseline."""
from pathlib import Path
import argparse
import copy
import json
import shutil
import xml.etree.ElementTree as ET

parser = argparse.ArgumentParser()
parser.add_argument('--source', type=Path, default=Path.home() / 'msqto/simulation/msqto_sim_v1')
parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parent / 'generated')
args = parser.parse_args()
source = args.source.expanduser().resolve()
out = args.output.expanduser().resolve()
if out.exists():
    raise SystemExit(f'Output already exists; nothing overwritten: {out}')

root = ET.parse(source / 'worlds/msqto_1003.sdf').getroot()
world = root.find('world')
assert world is not None
models = [m for m in world.findall('model') if m.get('name') == 'msqto_1003']
assert len(models) == 1, 'Expected one embedded custom model'
model = models[0]
base = model.find("link[@name='base_link']")
assert base is not None
expected = {0:(.03,.03), 1:(-.03,-.03), 2:(.03,-.03), 3:(-.03,.03)}
for i, xy in expected.items():
    link = model.find(f"link[@name='rotor_{i}']")
    assert link is not None
    pos = list(map(float, link.findtext('pose').split()))
    assert all(abs(pos[k]-xy[k]) < 1e-9 for k in (0,1)), 'Unexpected rotor geometry'
motors = [p for p in model.findall('plugin') if p.get('name') == 'gz::sim::systems::MulticopterMotorModel']
controllers = [p for p in model.findall('plugin') if p.get('name') == 'gz::sim::systems::MulticopterVelocityControl']
assert len(motors) == 4 and len(controllers) == 1
assert {int(p.findtext('actuator_number')) for p in motors} == {0,1,2,3}
maxima = {float(p.findtext('maxRotVelocity')) for p in motors}
assert len(maxima) == 1
for p in controllers:
    model.remove(p)
for p in motors:
    p.find('robotNamespace').text = 'msqto_bf'
    # Keep the baseline rotation directions, coefficients and time constants.
for p in model.findall('plugin'):
    if p.get('name') == 'gz::sim::systems::OdometryPublisher':
        p.find('odom_topic').text = '/msqto_bf/odometry'

name = 'msqto_1003_bf'
model.set('name', name)
world.set('name', 'msqto_bf_lab')
plugin = ET.Element('plugin', filename='MsqtoBetaflightBridge', name='msqto::BetaflightBridge')
ET.SubElement(plugin, 'enable_actuation').text = 'false'
ET.SubElement(plugin, 'max_rot_velocity').text = str(next(iter(maxima)))
model.insert(0, plugin)

# A narrow visual stripe makes rotation of the otherwise symmetric discs visible.
# Visual only: no change to mass, inertia, collisions or thrust.
for i in range(4):
    link = model.find(f"link[@name='rotor_{i}']")
    visual = ET.SubElement(link, 'visual', name='rotation_marker')
    ET.SubElement(visual, 'pose').text = '0.009 0 0.001 0 0 0'
    box = ET.SubElement(ET.SubElement(visual, 'geometry'), 'box')
    ET.SubElement(box, 'size').text = '0.016 0.002 0.0005'
    material = ET.SubElement(visual, 'material')
    ET.SubElement(material, 'ambient').text = '1 1 1 1'
    ET.SubElement(material, 'diffuse').text = '1 1 1 1'

mass = sum(float(link.findtext('inertial/mass')) for link in model.findall('link'))
assert abs(mass-.2) < 1e-8, 'Model mass differs from reviewed 200 g baseline'
ET.indent(root, space='  ')
out.mkdir(parents=True)
(out / 'worlds').mkdir()
world_path = out / 'worlds/msqto_1003_bf.sdf'
ET.ElementTree(root).write(world_path, encoding='utf-8', xml_declaration=True)
modeldir = out / 'models' / name
modeldir.mkdir(parents=True)
modelroot = ET.Element('sdf', version=root.get('version', '1.9'))
standalone = copy.deepcopy(model)
pose = standalone.find('pose')
if pose is not None:
    standalone.remove(pose)
modelroot.append(standalone)
ET.indent(modelroot, space='  ')
ET.ElementTree(modelroot).write(modeldir / 'model.sdf', encoding='utf-8', xml_declaration=True)
(modeldir / 'model.config').write_text(f'''<?xml version="1.0"?>
<model><name>{name}</name><version>1.0</version>
<sdf version="1.9">model.sdf</sdf>
<description>Experimental Betaflight SITL model; actuation initially inhibited.</description></model>
''')
report = {'source': str(source), 'mass_kg':mass, 'bf_to_rotor':[1,2,3,0],
          'max_speed_rad_s':next(iter(maxima)), 'actuation_enabled':False,
          'directions_by_rotor':{p.findtext('linkName'):p.findtext('turningDirection') for p in motors},
          'sensor_model':'Ideal physics-derived specific force, gyro and attitude; no noise or bias',
          'firmware_commit':'4fc1520c5a5decddc8ef07ad57c0e766ea8747ba'}
(out / 'integration_report.json').write_text(json.dumps(report, indent=2)+'\n')
print(f'Prepared world: {world_path}')
print('Preserved all four motor/thrust models; removed the original stabilization plugin.')
print('ACTUATION DISABLED for first sensor/packet check.')
print('Before enabling motors: verify yaw_motors_reversed against preserved spin directions.')
