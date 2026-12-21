"""One in-flight local VLM call. Frame input only, no acquisition or motion."""

from concurrent.futures import ThreadPoolExecutor

from .assessment import suspect
from .evaluate import describe


class FrameAnalysis:
    """For sequential frames with increasing timestamps in seconds. One instance per clip."""

    def __init__(self, analyzer, model, patterns, notify):
        self.analyzer = analyzer
        self.model = model
        self.patterns = patterns
        self.notify = notify
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.sequence = 0
        self.attempts = {}
        self.best = {}

    def collect(self, wait=False):
        if not self.pending:
            return
        job, person, seq = self.pending
        if not wait and not job.done():
            return
        job.result()
        self.pending = None
        if suspect(person, person.get("features")):
            self.notify("横たわり疑い", seq, person.get("track"))
        status = self.analyzer.attach(person, seq, person.get("vlm", {}), self.patterns)
        self.notify("照合", seq, dict(person, staff=status))

    def process(self, image, stamp):
        self.sequence += 1
        row = self.analyzer.detect(image, stamp)
        people = row["people"]
        for p in people:
            if p["priority"]:
                self.notify("横たわり疑い", self.sequence, p.get("track"))
        self.collect()
        active = {p["track"] for p in people if p["track"]}
        self.attempts = {k: v for k, v in self.attempts.items() if k in active}
        # Keep only the best recent, not-yet-submitted view per uninterrupted segment.
        self.best = {k: v for k, v in self.best.items() if k in active and stamp - v[1] <= 1}
        for p in people:
            key = p["track"]
            if not self.model or not key or p["crowded"]:
                continue
            count, last = self.attempts.get(key, (0, float("-inf")))
            # Reopen the analysis when the silhouette changes to a wide pose.
            wide = p["aspect"] >= 1
            if count >= 2 and not wide or stamp - last < 2:
                continue
            rank = (wide, -count, p["clear"], p["quality"])
            if key not in self.best or rank >= self.best[key][0]:
                self.best[key] = (rank, stamp, self.sequence, image.copy(), p.copy(), len(people))
        if self.best and not self.pending:
            key = max(self.best, key=lambda k: self.best[k][0])
            _, _, seq, frame, snapshot, n = self.best.pop(key)
            self.attempts[key] = (self.attempts.get(key, (0, 0))[0] + 1, stamp)
            job = self.worker.submit(
                describe, frame, snapshot, self.model, 0 if n > 1 else 0.15, 480, self.patterns
            )
            self.pending = job, snapshot, seq
        row["review"] = self.analyzer.tracks.report(people, stamp)
        return row

    def close(self):
        self.worker.shutdown(wait=True)
        self.collect(wait=True)
