from dataclasses import dataclass


class TimeRejected(ValueError):
    pass


@dataclass(frozen=True)
class AlignedTime:
    source_ns: int
    received_ns: int
    output_ns: int
    offset_ns: int


class TimeMapper:
    def __init__(self, mode, correction_ns=0, max_age_ns=500_000_000,
                 max_future_ns=100_000_000, clock_jump_ns=250_000_000):
        if mode not in ('preserve', 'host_anchor'):
            raise ValueError('mode must be preserve or host_anchor')
        if min(max_age_ns, max_future_ns, clock_jump_ns) <= 0:
            raise ValueError('time limits must be positive')
        self.mode = mode
        self.correction_ns = correction_ns
        self.max_age_ns = max_age_ns
        self.max_future_ns = max_future_ns
        self.clock_jump_ns = clock_jump_ns
        self.reset()

    def reset(self):
        self.anchor_ns = None
        self.last_source_ns = None
        self.last_output_ns = None
        self.last_received_ns = None
        self.last_steady_ns = None
        self.fault = ''

    def align(self, source_ns, received_ns, steady_ns, duration_ns=0):
        if self.fault:
            raise TimeRejected(self.fault)
        if source_ns <= 0 or received_ns <= 0 or duration_ns < 0:
            raise TimeRejected('invalid timestamp or duration')
        if self.last_received_ns is not None:
            host_delta = received_ns - self.last_received_ns
            steady_delta = steady_ns - self.last_steady_ns
            if abs(host_delta - steady_delta) > self.clock_jump_ns:
                self.fault = 'host clock jumped; reset input and downstream estimator'
                raise TimeRejected(self.fault)
        self.last_received_ns = received_ns
        self.last_steady_ns = steady_ns
        if self.last_source_ns is not None and source_ns <= self.last_source_ns:
            raise TimeRejected('source timestamp is not increasing; inspect source/restart')
        anchor_ns = self.anchor_ns
        if anchor_ns is None:
            anchor_ns = received_ns - duration_ns - source_ns if self.mode == 'host_anchor' else 0
        output_ns = source_ns + anchor_ns + self.correction_ns
        if output_ns <= 0:
            raise TimeRejected('mapped timestamp is not positive')
        if self.last_output_ns is not None and output_ns <= self.last_output_ns:
            raise TimeRejected('output timestamp is not increasing')
        if output_ns + duration_ns > received_ns + self.max_future_ns:
            raise TimeRejected('mapped sample is in the future')
        if received_ns - (output_ns + duration_ns) > self.max_age_ns:
            raise TimeRejected('mapped sample is stale; inspect latency or clock drift')
        self.anchor_ns = anchor_ns
        self.last_source_ns = source_ns
        self.last_output_ns = output_ns
        return AlignedTime(source_ns, received_ns, output_ns, anchor_ns + self.correction_ns)
