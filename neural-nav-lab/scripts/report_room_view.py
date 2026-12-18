"""Retain admission failures while auditing executed viewpoint proposals."""
import report_room_provisional as report
report.PROFILES.update({'room_traffic_fast_pause_v18':'room_fast_evaluation','room_traffic_viewpoint_v19':'room_view_evaluation'})
if __name__=='__main__':report.main()
