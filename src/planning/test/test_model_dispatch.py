#!/usr/bin/env python3
"""Public entry/identity checks in an isolated ROS domain; no goals or commands."""
import os
os.environ.update(ROS_DOMAIN_ID='216', ROS_LOCALHOST_ONLY='1')
import argparse
import json
from pathlib import Path
import shutil
import signal
import subprocess
import time
import numpy as np
import yaml
from ament_index_python.packages import get_package_prefix


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    config=out/'config';shutil.copytree(Path(__file__).resolve().parents[1]/'deployment/bringup/config/planning',config)
    maps=out/'maps';maps.mkdir();size=121
    grid=np.zeros((4,1,size,size),dtype='<f4');grid[2]=3.
    (maps/'map.bin').write_bytes(grid.tobytes()+np.array([[5.5,5.5,1.]],dtype='<f4').tobytes())
    (maps/'map.yaml').write_text(yaml.safe_dump({'format_version':3,'frame_id':'world','resolution':.1,
      'center':[0.,0.],'size':{'nx':size,'ny':size,'layers':1},'slices':{'h0':-1.,'dh':.5},
      'data':{'file':'map.bin','dtype':'float32_le','order':['item','layer','x','y'],
              'items':['cost','ground','ceiling','trav']},
      'obstacles':{'count':1,'fields':['x','y','z'],'offset_bytes':grid.nbytes},
      'layer_floor':[''],'provenance':{}}))
    def pcd(name,points):
      (maps/name).write_text('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'+
        f'WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n'+''.join(f'{x} {y} {z}\n' for x,y,z in points))
    pcd('ground.pcd',[(x/10.,y/10.,0.) for x in range(-60,61) for y in range(-60,61)])
    pcd('obstacles.pcd',[(5.5,5.5,1.)])
    binary=Path(get_package_prefix('global_planning'))/'lib/global_planning/global_node'
    results={}
    cases=[('config_pa002',None,[], 'pa002'),
      ('parameter_pa001',None,['-p','robot_type:=T01PA001'],'pa001'),
      ('serial_pa001_overrides_parameter','T01PA00100001',['-p','robot_type:=T01PA002'],'pa001'),
      ('serial_pa002_overrides_parameter','T01PA00200001',['-p','robot_type:=T01PA001'],'pa002'),
      ('unknown_serial_rejected','UNKNOWN00001',[],None)]
    scoped=out/'scoped.yaml';scoped.write_text(yaml.safe_dump({'/**':{'ros__parameters':{'robot_type':'T01PA002'}},
      '/selection/chosen':{'ros__parameters':{'robot_type':'T01PA001'}}}))
    cases.append(('remapped_node_scoped_yaml',None,['--params-file',str(scoped),'-r','__node:=chosen','-r','__ns:=/selection'],'pa001'))
    for name,serial,extra,expected in cases:
      env=dict(os.environ,ROS_LOG_DIR=str(out/'ros_logs'));env.pop('T01_SN',None)
      if serial:env['T01_SN']=serial
      log=out/(name+'.log')
      with log.open('w') as stream:
        p=subprocess.Popen([str(binary),'--ros-args','-p','config_dir:='+str(config),'-p','maps_dir:='+str(maps),
          '-p','base_height_from_tf:=false',*extra],stdout=stream,stderr=subprocess.STDOUT,env=env,start_new_session=True)
        try:
          until=time.monotonic()+8.
          while time.monotonic()<until:
            text=log.read_text()
            ready='T01 global ready' in text if expected=='pa002' else '已发布可停车区域边界' in text
            if expected is None and p.poll() is not None:break
            if ready or p.poll() is not None:break
            time.sleep(.04)
          text=log.read_text()
          if expected is None:passed=p.poll() not in (None,0) and 'Selected ' not in text
          elif expected=='pa002':passed='Selected pa002 planning backend' in text and 'T01 global ready' in text and p.poll() is None
          else:passed='Selected pa001 planning backend' in text and '机器人模型 ackermann' in text and '已发布可停车区域边界' in text and p.poll() is None
          results[name]={'passed':passed,'expected':expected,'log':str(log),'serial':serial}
          print(('PASS ' if passed else 'FAIL ')+name,flush=True)
        finally:
          if p.poll() is None:
            os.killpg(p.pid,signal.SIGINT)
            try:p.wait(timeout=4)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=3)
    result={'passed':all(v['passed'] for v in results.values()),'cases':results}
    (out/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    return 0 if result['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
