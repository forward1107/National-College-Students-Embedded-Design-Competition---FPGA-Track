"""V22 release verification entry point. No hardware or serial access."""
import argparse
from verify_encoder_project import main
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--export',action='store_true')
 main(p.parse_args().export)
