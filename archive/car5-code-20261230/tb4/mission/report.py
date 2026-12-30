"""Persist the observed milestones of one supervised or automatic mission."""
from datetime import datetime, timezone
import json
import time


class MissionReport:
    def __init__(self, folder, mode):
        started = datetime.now(timezone.utc)
        stamp = started.strftime('%Y%m%dT%H%M%S%fZ')
        self.path = folder / f'mission_{stamp}.json'
        self.start = time.monotonic()
        self.record = dict(
            schema=1, mode=mode, started_utc=started.isoformat(),
            status='running', last_phase='startup', events=[],
        )
        self.warned = False
        self._save()

    def mark(self, phase, **details):
        self.record['last_phase'] = phase
        self.record['events'].append(
            dict(phase=phase, elapsed_sec=round(time.monotonic() - self.start, 3), **details)
        )
        self._save()

    def finish(self, status, reason=None):
        self.record.update(status=status, finished_utc=datetime.now(timezone.utc).isoformat())
        if reason:
            self.record['reason'] = reason
        self._save()

    def _save(self):
        temporary = self.path.with_suffix('.tmp')
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary.write_text(
                json.dumps(self.record, ensure_ascii=False, indent=2, allow_nan=False) + '\n',
                encoding='utf-8',
            )
            temporary.replace(self.path)
        except (OSError, ValueError) as error:
            if not self.warned:
                print(f'【报告未能写入】{error}。请保留终端输出。', flush=True)
                self.warned = True


def ignore_event(_phase, **_details):
    return None
