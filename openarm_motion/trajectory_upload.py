"""Bounded staging buffer for a trajectory sent over the SSH control stream."""
import base64
import hashlib
import json
import math


INLINE_BYTES = 8192
CHUNK_BYTES = 2048
MAX_BYTES = 2_000_000
MAX_SECONDS = 240.
MAX_LIFETIME = MAX_SECONDS + 2010.  # Up to 1,000 PC scene checks at 2 s each.
IDLE_SECONDS = 5.


def encode_trajectory(data):
    return json.dumps(data, separators=(',', ':'), allow_nan=False).encode('ascii')


class TrajectoryUpload:
    def __init__(self, request, now):
        self.goal = request.get('goal')
        self.token = self.goal  # The goal id is reserved once for this entire upload.
        self.epoch = request.get('epoch')
        self.length = request.get('length')
        self.deadline = request.get('deadline')
        self.digest = request.get('digest')
        if not isinstance(self.goal, str) or not 1 <= len(self.goal) <= 100:
            raise ValueError('Invalid upload goal')
        if type(self.length) is not int or not INLINE_BYTES < self.length <= MAX_BYTES:
            raise ValueError('Invalid trajectory upload size')
        if (type(self.deadline) not in (int, float) or not math.isfinite(self.deadline)
                or not 0 < self.deadline - now <= MAX_LIFETIME):
            raise ValueError('Trajectory upload deadline expired or out of range')
        if not isinstance(self.digest, str) or len(self.digest) != 64:
            raise ValueError('Invalid trajectory upload digest')
        self.started = self.last = now
        self.data = bytearray()
        self.path = None
        self.validating = False

    def expired(self, now):
        if now >= self.deadline:
            return True
        if self.path is not None:
            return False  # Prepared; the PC now checks the current collision scene.
        return now-self.started >= MAX_SECONDS or (not self.validating and now-self.last >= IDLE_SECONDS)

    def append(self, offset, chunk, now):
        if self.data is None or type(offset) is not int or offset != len(self.data):
            raise ValueError('Unexpected trajectory chunk offset or phase')
        want = min(CHUNK_BYTES, self.length - offset)
        if not want or not isinstance(chunk, str) or len(chunk) != 4 * ((want + 2) // 3):
            raise ValueError('Invalid trajectory chunk length')
        decoded = base64.b64decode(chunk, validate=True)
        if len(decoded) != want:
            raise ValueError('Invalid decoded trajectory chunk length')
        self.data.extend(decoded)
        self.last = now

    def finish_input(self):
        if self.data is None or len(self.data) != self.length or hashlib.sha256(self.data).hexdigest() != self.digest:
            raise ValueError('Incomplete trajectory upload or digest mismatch')
        data, self.data = self.data, None
        self.validating = True
        return data
