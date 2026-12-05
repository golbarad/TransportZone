#!/usr/bin/env python3
import argparse, subprocess, sys, os
from pathlib import Path
import xml.etree.ElementTree as E
ROOT=Path(__file__).resolve().parents[1]
def package(name): return Path(subprocess.check_output(['rospack','find',name],text=True).strip())
def main():
    p=argparse.ArgumentParser(); p.add_argument('--seed',type=int,default=42); p.add_argument('--gui',action='store_true'); p.add_argument('--drone',action='store_true'); a=p.parse_args(); subprocess.check_call([sys.executable,str(ROOT/'scripts/generate_world.py'),'--seed',str(a.seed)])
    if not a.drone: os.execvp('roslaunch',['roslaunch','nto_polygon','polygon.launch','gui:='+str(a.gui).lower()])
    # Adapt a copy of upstream launch; leave vendor files unchanged.
    sim=E.parse(package('clover_simulation')/'launch/simulator.launch'); root=sim.getroot(); found=False
    for inc in root.findall('include'):
        if 'empty_world.launch' in inc.get('file',''):
            for arg in inc.findall('arg'):
                if arg.get('name')=='world_name': arg.set('value',str(ROOT/'worlds/polygon.world')); found=True
        if inc.get('file','').endswith('/clover.launch'):
            # Disable built-in ArUco and launch configured copy separately.
            for arg in list(inc.findall('arg')):
                if arg.get('name')=='aruco': inc.remove(arg)
            E.SubElement(inc,'arg',name='aruco',value='false')
    if not found: raise RuntimeError('Unsupported simulator.launch: world_name not found')
    ar=E.parse(package('clover')/'launch/aruco.launch'); arroot=ar.getroot()
    for arg in arroot.findall('arg'):
        if arg.get('name')=='aruco_map': arg.set('default','true')
        if arg.get('name')=='length': arg.set('default','0.4')
    for node in arroot.findall('node'):
        if node.get('name')=='aruco_map':
            for param in node.findall('param'):
                if param.get('name')=='map': param.set('value',str(ROOT/'config/nto_map.txt'))
    arpath=ROOT/'launch/generated_aruco.launch'; ar.write(arpath,encoding='utf-8'); E.SubElement(root,'include',file=str(arpath)); node=E.SubElement(root,'node',pkg='nto_polygon',type='platform_controller.py',name='platform_controller',output='screen'); E.SubElement(node,'rosparam',command='load',file=str(ROOT/'config/platform.yaml')); path=ROOT/'launch/generated_simulation.launch'; sim.write(path,encoding='utf-8'); os.execvp('roslaunch',['roslaunch',str(path),'gui:='+str(a.gui).lower()])
if __name__=='__main__': main()
