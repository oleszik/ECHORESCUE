"""Build the local integer-only clustering accelerator; no downloaded packages."""
import hashlib,json,subprocess
from pathlib import Path
root=Path(__file__).resolve().parents[1]
source=root/'echorescue_nav/ordered_components.cpp'
target=source.with_name('_ordered_components.so')
temporary=target.with_suffix('.so.tmp')
command=['g++','-std=c++17','-O3','-fPIC','-shared',str(source),'-o',str(temporary)]
subprocess.run(command,check=True);temporary.replace(target)
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
record=dict(compiler=subprocess.check_output(['g++','--version'],text=True).splitlines()[0],command=command,
            source_sha256=sha(source),binary_sha256=sha(target))
target.with_name('_ordered_components_build.json').write_text(json.dumps(record,indent=2)+'\n')
print(json.dumps(record,indent=2))
