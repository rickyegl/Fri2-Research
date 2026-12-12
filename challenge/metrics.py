"""Aggregate all starts, including stopped runs. No filtering to best trials."""
import argparse,json
from pathlib import Path
from .plan import audit,check

def summary(logs):
    check(len(logs)>0,'no runs')
    kinds={log.get('synthetic') for log in logs}
    check(len(kinds)==1 and None not in kinds,'missing or mixed provenance')
    stats=[audit(log) for log in logs]
    minutes=sum(log['elapsed_s'] for log in logs)/60
    return dict(synthetic=logs[0]['synthetic'],starts=len(logs),
        clean_runs=sum(r['clean_complete'] for r in stats),
        max_score_runs=sum(r['max_score_reported'] for r in stats),
        verified_per_minute=sum(r['correct_transfers'] for r in stats)/minutes,
        clean_per_minute=sum(r['correct_transfers'] for r in stats if r['clean_complete'])/minutes,
        misses=sum(len(r['failed_or_duplicate_attempts']) for r in stats),
        uncompleted=sum(len(r['missing']) for r in stats))

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('logs',type=Path,nargs='+')
    print(json.dumps(summary([json.loads(p.read_text()) for p in p.parse_args().logs]),indent=2))
