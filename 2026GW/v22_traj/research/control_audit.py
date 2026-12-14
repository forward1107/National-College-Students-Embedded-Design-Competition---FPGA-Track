from pathlib import Path
import json
release=Path(__file__).resolve().parents[1]/'docs/release_profile.json'
if release.is_file() and json.loads(release.read_text('utf-8'))['kind']=='user_tuned_defaults':
 from user_profile_audit import main
else:
 from v20_audit import main
if __name__=='__main__':main()
