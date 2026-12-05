import subprocess, sys, pathlib, xml.etree.ElementTree as E
root=pathlib.Path(__file__).resolve().parents[1]
def run(seed):
    subprocess.check_call([sys.executable,str(root/'scripts/generate_world.py'),'--seed',str(seed)])
    return (root/f'ground_truth/ground_truth_{seed}.csv').read_bytes()
a=run(42); assert a==run(42); assert a!=run(43)
assert len((root/'config/nto_map.txt').read_text().splitlines())==81
assert len(E.parse(root/'worlds/polygon.world').findall('./world/model'))==92
print('OK')
