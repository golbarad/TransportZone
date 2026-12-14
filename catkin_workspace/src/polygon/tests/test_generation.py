import math
import subprocess, sys, pathlib, xml.etree.ElementTree as E
import yaml
root=pathlib.Path(__file__).resolve().parents[1]
def run(seed):
    subprocess.check_call([sys.executable,str(root/'scripts/generate_world.py'),'--seed',str(seed)])
    return (root/f'ground_truth/ground_truth_{seed}.csv').read_bytes()
a=run(42); assert a==run(42); assert a!=run(43)
assert len((root/'config/nto_map.txt').read_text().splitlines())==81
world = E.parse(root / 'worlds/polygon.world')
config = yaml.safe_load((root / 'config/polygon.yaml').read_text(encoding="utf-8"))
# Пол, 80 меток, столб, платформа и заданное число грузов и контейнеров.
assert len(world.findall('./world/model')) == 83 + config['cargo_count'] + config['container_count']
platform = world.find("./world/model[@name='mobile_platform']")
assert platform.findtext('static') == 'false'
assert platform.findtext('link/kinematic') == 'true'
deck_z = yaml.safe_load((root / 'config/drone.yaml').read_text(encoding="utf-8"))['deck_z']
for part in ('collision', 'visual'):
    deck = platform.find(f"link/{part}[@name='deck_{part}']")
    center_z = float(deck.findtext('pose').split()[2])
    thickness = float(deck.findtext('geometry/box/size').split()[2])
    assert math.isclose(center_z + thickness / 2, deck_z)
marker_pose = platform.findtext("link/visual[@name='landing_visual']/pose")
assert math.isclose(float(marker_pose.split()[2]), deck_z + 0.001)
print('OK')
