"""The virtual clock: a whole number of microseconds that only the emulator moves.

Nothing in the fakes reads the clock on the wall. Events are scheduled on this clock; running it
until a time (or until the next event) executes them in order, ties in the order they were scheduled.
"""
import heapq


class Clock:
    def __init__(self, start_us=0):
        self.now = int(start_us)
        self._heap = []  # (time_us, sequence, handle)
        self._seq = 0

    def schedule(self, time_us, fn):
        """Run fn() when the clock reaches time_us (never in the past). Returns a handle for cancel()."""
        time_us = int(time_us)
        if time_us < self.now:
            raise ValueError("cannot schedule at %d us: the clock is at %d us" % (time_us, self.now))
        handle = [fn]
        heapq.heappush(self._heap, (time_us, self._seq, handle))
        self._seq += 1
        return handle

    def schedule_in(self, delay_us, fn):
        return self.schedule(self.now + int(delay_us), fn)

    @staticmethod
    def cancel(handle):
        handle[0] = None

    def next_time(self):
        """Time of the next live event, or None."""
        while self._heap and self._heap[0][2][0] is None:
            heapq.heappop(self._heap)
        return self._heap[0][0] if self._heap else None

    def run_next(self):
        """Move to the next event and run it. Returns False if there is none."""
        t = self.next_time()
        if t is None:
            return False
        _, _, handle = heapq.heappop(self._heap)
        self.now = t
        fn, handle[0] = handle[0], None
        fn()
        return True

    def run_until(self, time_us):
        """Run every event up to and including time_us, then leave the clock at time_us."""
        time_us = int(time_us)
        if time_us < self.now:
            raise ValueError("the clock does not go back")
        while True:
            t = self.next_time()
            if t is None or t > time_us:
                break
            self.run_next()
        self.now = time_us

    def advance(self, dt_us):
        self.run_until(self.now + int(dt_us))
