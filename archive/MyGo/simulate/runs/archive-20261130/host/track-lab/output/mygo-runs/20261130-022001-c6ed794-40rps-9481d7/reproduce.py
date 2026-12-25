"""Rebuild the local MyGo commit and archive new independent runs in the track lab."""
import os,sys,json,hashlib,subprocess,time,shutil
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory
from uuid import uuid4
from datetime import datetime
REV='c6ed7942deaa31944647da2f4a3a011d49365446'
BASE='1cf0d7c10f667abf3af46e28264ea6149debd90c'
LAB=next(p for p in (Path.cwd()/'host/track-lab',*Path(__file__).resolve().parents) if (p/'mygo.py').exists())
sys.path.insert(0,str(LAB))
import mygo
from mygo_archive import encoded, save_trial, publish_batch
from mygo_vision import compile_probe
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
    repo=LAB.parents[1];archive=LAB/'output/mygo-runs'
    def git(*args):return subprocess.check_output(['git',*args],cwd=repo).decode('utf8').strip()
    assert git('rev-parse',REV+'^')==BASE
    cfg=json.loads((LAB/'ground-model.json').read_bytes());stamp=datetime.now().astimezone()
    dest=archive/(stamp.strftime('%Y%m%d-%H%M%S')+'-'+REV[:7]+'-40rps-'+uuid4().hex[:6])
    cases=[(i,15,15,{},f'15 ms · 独立冷启动 {i}') for i in range(1,6)]
    cases += [(6,20,20,{},'20 ms · 相机对照'),(7,85,60,{},'85 ms · 标准相机'),
              (8,15,30,{},'15 ms · 首场延迟 30 ms'),(9,15,15,{'grip':.9},'15 ms · 偏航响应 90%'),
              (10,15,15,{'open_voltage':8.1},'15 ms · 开路电压 8.10 V')]
    with TemporaryDirectory() as temp, TemporaryDirectory(dir=LAB/'output') as out:
        temp=Path(temp);stage=Path(out)/'runs';stage.mkdir()
        tree,version,_,guard=mygo.sources(temp,REV,None)
        exe=mygo.build(temp,tree,1,guard,True);h=sha(exe);probe=compile_probe(temp,tree)
        assert probe and version==REV
        creation_time=int(git('show','-s','--format=%ct',REV))
        def run(spec):
            i,period,age,override,label=spec
            target=stage/f'run-{i:02d}'; target.mkdir()
            name='mygo-highspeed' if period==85 else 'mygo-highspeed-fastcam'
            scenario=dict(label=f'MyGo {REV[:7]} · 40 圈/秒 · '+label,version=REV,
                          enabled=1,press_s3=True,limit_ms=120000,high_speed=True,clock_step_ms=1)
            model={**cfg,'camera_period_ms':period,'capture_age_ms':age,**override}
            started=datetime.now().astimezone().isoformat(timespec='milliseconds')
            r=mygo.simulate(exe,model,target,name,scenario,probe)
            meta=dict(started_at=started,host_executable_sha256=h,clock_step_ms=1,revision_time=creation_time,ordinal=i,
                      batch_time=stamp.strftime('%Y-%m-%d %H:%M:%S'),source_commit=REV,parent_commit=BASE)
            entry=save_trial(target,dest/target.name,r,meta)
            assert r['vision'] and (target/'index.html').is_file()
            for idx in {f['tile']//128 for f in r['frames'] if 'tile' in f}:
                assert (target/(r['atlas']+f'-{idx}.jpg')).is_file()
            return entry,r['summary'],r['host_pid']
        with ThreadPoolExecutor(3) as pool:results=list(pool.map(run,cases))
        assert len({x[2] for x in results[:5]})==5 and len({x[0]['frames_sha256'] for x in results[:5]})==1
        shutil.copyfile(Path(__file__),stage/'reproduce.py')
        (stage/'provenance.json').write_text(json.dumps(dict(commit=REV,parent=BASE,
            compiler=__import__('subprocess').check_output(['gcc','-dumpfullversion'],text=True).strip(),executable_sha256=h,
            model_sha256=sha(LAB/'ground-model.json'),track_sha256=sha(LAB/'track.jpg'),
            modules={k:sha(LAB/k) for k in ['plant.py','mygo.py','mygo_board.c','mygo_vision.py']},
            flags=['-O2','-DMYGO_ENABLE_DRIVE=1','-DMYGO_HIGH_SPEED_MODE=1'],cold_start_pids=[x[2] for x in results]),
            ensure_ascii=False,indent=2),encoding='utf8')
        publish_batch(stage,dest,[x[0] for x in results])
        for entry,s,pid in results:print(entry['ordinal'],s['lap'],s['fault'],s['time_s'],s['peak_sampled_mean_wheel_rps'],pid)
    print(dest)
if __name__=='__main__':main()

