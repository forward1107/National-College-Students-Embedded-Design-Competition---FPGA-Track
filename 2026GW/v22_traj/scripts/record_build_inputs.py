"""Record all implementation inputs before running Gowin."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json
R=Path(__file__).resolve().parents[1]
def inputs():
 return sorted([p for p in (R/'src').iterdir() if p.is_file()]+[R/'test_lqr_AI_v22.gprj',R/'scripts/build.tcl',R/'scripts/build_project.tcl',R/'impl/test_lqr_AI_v22_process_config.json',R/'impl/project_process_config.json'])
def digests():return {p.relative_to(R).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs()}
if __name__=='__main__':
 (R/'docs/build_inputs.json').write_text(json.dumps(dict(started_utc=datetime.now(timezone.utc).isoformat(),sha256=digests()),indent=2)+'\n','utf-8')

