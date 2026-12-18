import argparse,json,hashlib,time
from pathlib import Path
from echorescue_nav.room_sensor_discrimination_benchmark import run_benchmark


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--trials',type=int,default=16);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    if not 1<=a.trials<=1000:raise ValueError('Trials must be 1..1000')
    start=time.perf_counter();result=run_benchmark(a.trials)
    result['elapsed_seconds']=time.perf_counter()-start
    result['source_sha256']={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in ['echorescue_nav/room_sensor_discrimination_benchmark.py','scripts/benchmark_room_sensor_discrimination.py','echorescue_nav/room_dense_probe_sensor.py','echorescue_nav/room_responsive_probe_sensor.py','echorescue_nav/room_probe_sensor.py','echorescue_nav/geometry.py','echorescue_nav/room_static_prior.py']}
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:result[k] for k in ['sequences','trials','elapsed_seconds']}))

if __name__=='__main__':main()
