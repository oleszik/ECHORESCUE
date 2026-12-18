"""Compare observation-pause runs without promoting an experimental profile."""
import report_room_provisional as report
report.PROFILES.update({'room_traffic_faces_strict_v16b':'room_faces_strict_evaluation','room_traffic_observation_pause_v17':'room_pause_evaluation'})
if __name__=='__main__':report.main()
