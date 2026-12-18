"""Use the retained-development report with the v13 admission assessor."""
import report_room_admission as report
from echorescue_nav.room_reserve_evaluation import assess
report.assess=assess
if __name__=='__main__':report.main()
