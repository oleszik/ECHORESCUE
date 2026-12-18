"""Summarize measured-background development runs without promoting them."""
import json
from pathlib import Path
import report_room_provisional as report

report.PROFILES.update({
    'room_traffic_background_v15': 'room_background_evaluation',
    'room_traffic_background_patches_v15b': 'room_background_patches_evaluation',
})

if __name__ == '__main__':
    report.main()
