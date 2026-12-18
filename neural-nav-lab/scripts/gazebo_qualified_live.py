"""Launch the selected fully qualified lab controller, preserving older viewers."""
import os,sys
from echorescue_nav.qualified_model import selected_card
_,card=selected_card();script={'mission':'scripts/gazebo_mission_live.py','evasive':'scripts/gazebo_evasive_live.py','outage':'scripts/gazebo_outage_live.py'}[card['runtime_kind']]
os.execv(sys.executable,[sys.executable,script,*sys.argv[1:]])
