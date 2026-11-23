"""Filesystem recorder; no Maix SDK dependency, so the wire/storage path is testable."""
import csv
import json
import os
import struct
import time as record_time
from record_protocol import encode

CSV_HEADER = ["session", "seq", "frame_t_ms", "m1_t_ms", "m2_t_ms", "m3_t_ms",
              "m1_raw_units", "m2_raw_units", "m3_raw_units",
              "m1_deg", "m2_deg", "m3_deg",
              "m1_status", "m2_status", "m3_status",
              "m1_flags", "m2_flags", "m3_flags", "valid_mask", "arrival_monotonic_ms"]


class Recorder:
    def __init__(self, directory="/root/arm_motion_records", nonce=None, durable=True):
        os.makedirs(directory, exist_ok=True)
        self.directory = directory
        self.durable = durable
        self.offer = nonce or int.from_bytes(os.urandom(4), "little") or 1
        self.session = None
        self.file = None
        self.writer = None
        self.rows = self.flushed_rows = 0
        self.last_payload = None
        self.last_closed = None
        self.path = ""
        self.state = "READY"
        self.last_seen = self.last_sync = 0
        self.meta = {}
        self.last_values = None

    def _sync(self):
        self.file.flush()
        if self.durable:
            os.fsync(self.file.fileno())
        self.flushed_rows = self.rows

    def _metadata(self):
        temp = self.path + ".json.tmp"
        with open(temp, "w", encoding="utf-8") as output:
            json.dump(self.meta, output, ensure_ascii=False, indent=2)
            output.flush()
            if self.durable:
                os.fsync(output.fileno())
        os.replace(temp, self.path + ".json")

    def _ack(self, kind, session, sequence):
        return encode("A", session, sequence, kind.encode("ascii") + struct.pack("<I", self.rows))

    def _error(self, session, sequence, code):
        return encode("F", session, sequence, bytes([code]))

    def ready_packet(self):
        if self.session is None and self.state != "DISK ERROR":
            return encode("R", self.offer)
        return None

    def _begin(self, session, payload, now):
        if hasattr(os, "statvfs"):
            stat = os.statvfs(self.directory)
            if stat[4] * stat[1] < 16 * 1024 * 1024:
                raise OSError("less than 16 MiB free")
        base = struct.unpack("<qqqH", payload)
        if not 20 <= base[3] <= 1000:
            raise ValueError("invalid sample interval")
        stamp = record_time.strftime("%Y%m%d_%H%M%S", record_time.gmtime())
        for suffix in range(1000):
            path = os.path.join(self.directory, "arm_%s_%08X_%03d.csv" % (stamp, session, suffix))
            try:
                self.file = open(path, "x", newline="", encoding="utf-8")
                break
            except FileExistsError:
                continue
        else:
            raise OSError("no free filename")
        self.path = path
        self.rows = self.flushed_rows = 0
        self.last_payload = self.last_values = None
        self.meta = {"format": "ARM_RECORD_R1", "state": "recording", "session": session,
                     "base_units": list(base[:3]), "nominal_period_ms": base[3],
                     "units_per_motor_revolution": 65536, "angle_kind": "motor shaft, relative to PA0 zero",
                     "axis_order": ["M1 base", "M2 forearm", "M3 shoulder"],
                     "note": "Sequential axis samples; use individual timestamps. Not joint angles.",
                     "csv": os.path.basename(path), "rows": 0}
        self.writer = csv.writer(self.file, lineterminator="\n")
        self.writer.writerow(CSV_HEADER)
        self._sync()
        self._metadata()
        self.start_payload = payload
        self.session = session
        self.last_seen = self.last_sync = now
        self.state = "ARMED / COUNTDOWN"
        print("ARM RECORD FILE:", path, flush=True)

    def _finish(self, state, now, reason=None):
        if self.file is None:
            return
        self.meta.update(state=state, rows=self.rows, end_reason=reason, closed_monotonic_ms=now)
        self._sync()
        self._metadata()
        self.file.close()
        self.file = self.writer = None
        self.session = None
        self.offer = (self.offer + 1) & 0xFFFFFFFF or 1
        self.state = "SAVED" if state in ("complete", "cancelled") else "INCOMPLETE"
        print("ARM RECORD %s: %s (%d rows)" % (self.state, self.path, self.rows), flush=True)

    def handle(self, frame, now):
        kind, session, sequence, payload = frame
        if self.state == "DISK ERROR":
            return self._error(session, sequence, 1)
        try:
            if kind == "S" and len(payload) == 26 and sequence == 0:
                if self.session == session and payload == self.start_payload:
                    self.last_seen = now
                    return self._ack("S", session, sequence)
                if self.session is not None or session != self.offer:
                    return self._error(session, sequence, 2)
                self._begin(session, payload, now)
                return self._ack("S", session, sequence)
            if kind == "E" and self.last_closed == (session, sequence, payload):
                return self._ack("E", session, sequence)
            if session != self.session:
                return self._error(session, sequence, 3)
            if kind == "D" and len(payload) == 46:
                self.last_seen = now
                if sequence == self.rows - 1 and payload == self.last_payload:
                    return self._ack("D", session, sequence)
                if sequence != self.rows:
                    return self._error(session, sequence, 4)
                values = struct.unpack("<IIIIqqqBBBBBB", payload)
                t, *rest = values
                ticks, raw, status, flags = rest[:3], rest[3:6], rest[6:9], rest[9:12]
                valid = [status[i] == 0 and not (flags[i] & 1) for i in range(3)]
                degrees = [(raw[i] - self.meta["base_units"][i]) * 360.0 / 65536 if valid[i] else None
                           for i in range(3)]
                mask = sum((1 << i) for i in range(3) if valid[i])
                row = ["%08X" % session, sequence, t] + list(ticks) + list(raw)
                row += ["%.6f" % angle if angle is not None else "" for angle in degrees]
                row += list(status) + list(flags) + [mask, now]
                self.writer.writerow(row)
                self.rows += 1
                self.last_payload = payload
                self.last_values = degrees
                self.state = "RECORDING"
                return self._ack("D", session, sequence)
            if kind == "E" and len(payload) == 9:
                elapsed, count, reason = struct.unpack("<IIB", payload)
                if count != self.rows or sequence != count or reason > 3:
                    return self._error(session, sequence, 5)
                self.meta["elapsed_ms"] = elapsed
                self._finish("read_error" if reason == 2 else "cancelled" if reason == 3 else "complete", now, reason)
                self.last_closed = (session, sequence, payload)
                return self._ack("E", session, sequence)
            return self._error(session, sequence, 6)
        except OSError as exc:
            print("ARM RECORD DISK ERROR:", repr(exc), flush=True)
            self.state = "DISK ERROR"
            # Never acknowledge successful storage after an I/O error.
            if self.file is not None:
                try:
                    self.file.close()
                except OSError:
                    pass
            self.file = self.writer = None
            return self._error(session, sequence, 1)
        except (ValueError, struct.error) as exc:
            print("ARM RECORD BAD PACKET:", repr(exc), flush=True)
            return self._error(session, sequence, 7)

    def tick(self, now):
        if self.session is None or self.state == "DISK ERROR":
            return
        if now - self.last_seen > 10000:
            self._finish("incomplete: link_timeout", now)
        elif now - self.last_sync >= 1000:
            self._sync()
            self.last_sync = now

    def close(self, now):
        if self.file is not None:
            self._finish("incomplete: logger_exit", now)
