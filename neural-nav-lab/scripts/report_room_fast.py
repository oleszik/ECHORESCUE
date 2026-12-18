"""Audit the accelerator and baseline using identical acceptance rules."""
import report_room_provisional as report
report.PROFILES.update({'room_traffic_observation_pause_v17':'room_pause_evaluation','room_traffic_fast_pause_v18':'room_fast_evaluation'})
if __name__=='__main__':report.main()
