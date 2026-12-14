from pathlib import Path
import hashlib,json,zipfile
R=Path(__file__).resolve().parents[1]
import subprocess,sys
subprocess.run([sys.executable,str(R/'scripts/verify_encoder_project.py'),'--export'],cwd=R,check=True)
v=json.loads((R/'docs/validation_encoder.json').read_text('utf-8'))
assert v['passed']
# A successful verification preserves the exported file identity after checking it.
v['exported_file']='test_lqr_AI_v22.fs'
assert (R/v['exported_file']).is_file()
assert hashlib.sha256((R/v['exported_file']).read_bytes()).hexdigest()==v['bitstream_sha256']
folders=('src','tools','sim','scripts','research','docs','backup')
files=[p for folder in folders for p in (R/folder).rglob('*') if p.is_file()
       and '__pycache__' not in p.parts and not (folder=='sim' and ('build' in p.relative_to(R/folder).parts or p.suffix not in ('.sv','.txt')))]
files+=[R/'README.md',R/'test_lqr_AI_v22.gprj',R/'test_lqr_AI_v22.fs',R/'test_lqr_AI_v22.fs.sha256']
files += [R/'sim/build'/(n+'.log') for n in v['rtl_tests']]
files += [R/'sim/build'/n for n in ['tb_l20_plant.log','plant_positive.csv','plant_negative.csv','l18_direction_matrix.csv']]
files+=[p for p in (R/'impl').rglob('*') if p.is_file() and (p.suffix in ('.log','.html','.txt','.tcl') or p.name=='test_lqr_AI_v22.fs')]
files += [R/'impl/gwsynthesis/test_lqr_AI_v22.vg']
files += [R/'impl'/(NAME+'_process_config.json') for NAME in ['test_lqr_AI_v22','project']]
files=sorted(set(files));manifest={p.relative_to(R).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
for n in ['impl/test_lqr_AI_v22_process_config.json','impl/project_process_config.json']:
 assert n in manifest and json.loads((R/n).read_text('utf-8'))['TopModule']=='test_lqr_AI_v22','Missing packaged GUI top setting'
(R/'manifest.sha256.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
files.append(R/'manifest.sha256.json')
out=R.parent/'test_lqr_AI_v22_encoder_bram.zip'
with zipfile.ZipFile(out,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as z:
 for p in files:z.write(p,R.name+'/'+p.relative_to(R).as_posix())
print(out,len(files),'files')
import shutil
standalone=R.parent/'test_lqr_AI_v22_encoder.fs'
shutil.copy2(R/v['exported_file'],standalone)
for p in (out,standalone):
 p.with_name(p.name+'.sha256').write_text(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.name+'\n',encoding='ascii')
print('Standalone bitstream:',standalone)

