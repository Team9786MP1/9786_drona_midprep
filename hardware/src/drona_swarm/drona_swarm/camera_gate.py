"""One-use capture tickets bound to the server's monotonic clock."""
import math
import secrets
import threading
import time

MAX_OUTSTANDING=16


class FrameGate:
    def __init__(self, max_age=.18):
        self.max_age=max_age;self.lock=threading.Lock();self.tickets={}
        self.last_seq=-1;self.last_media=-1.;self.session=secrets.token_urlsafe(16)

    def issue(self, ros_time, monotonic=None):
        t=time.monotonic() if monotonic is None else monotonic
        with self.lock:
            self.tickets={k:v for k,v in self.tickets.items() if 0<=t-v[0]<=self.max_age}
            # Up to 3 frames in flight, each may hold a fetched ticket and one returned with an upload reply;
            # unused tickets only clear after max_age, so a cap of 4 starved the page ( 429 ).
            if len(self.tickets)>=MAX_OUTSTANDING:raise ValueError('too many outstanding frames')
            token=secrets.token_urlsafe(20);self.tickets[token]=(t,ros_time)
            return {'ticket':token,'session':self.session,'max_age_ms':int(self.max_age*1000)}

    def accept(self, token, seq, media_time, monotonic=None):
        t=time.monotonic() if monotonic is None else monotonic
        with self.lock:
            timing=self.tickets.pop(token,None)
            if timing is None:raise ValueError('unknown or replayed capture ticket')
            if not 0<=t-timing[0]<=self.max_age:raise ValueError('frame exceeded capture latency budget')
            if seq<=self.last_seq or not math.isfinite(media_time) or media_time<=self.last_media:
                raise ValueError('duplicate or out-of-order browser video frame')
            self.last_seq=seq;self.last_media=media_time
            # Ticket age bounds browser frame selection/JPEG/upload time.
            # Camera/driver buffering before decoded-frame delivery is not measured here.
            return timing[1],t-timing[0]
