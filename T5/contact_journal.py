"""Read Gazebo's local per-physics-step contact journal for a Judge time window."""

import argparse
import json
import math


class ContactJournal:
    def __init__(self, path, world, tracker_type, step_ns):
        self.path = path
        self.header = f't5-contacts-v1\t{world}\t{step_ns}\n'.encode()
        self.tracker_type = tracker_type
        self.step = step_ns
        self.started = None

    def start(self, stamp):
        self.started = stamp

    def received_sample(self):
        try:
            with open(self.path, 'rb') as journal:
                return journal.readline() == self.header and journal.readline().endswith(b'\n')
        except OSError:
            return False

    def close(self):
        pass

    def report(self, end):
        # Replaying the file allows independent windows for physical goal and action termination.
        tracker = self.tracker_type()
        tracker.started = self.started
        first_step = self.started // self.step * self.step
        last_step = (end + self.step - 1) // self.step * self.step
        expected = first_step
        frames = feedback_frames = parse_errors = 0
        first_missing = error = None
        try:
            with open(self.path, 'rb') as journal:
                if journal.readline() != self.header:
                    raise ValueError('unexpected journal version, world or physics step')
                for line in journal:
                    if not line.endswith(b'\n'):
                        break  # Writer may still be extending the final row.
                    try:
                        raw_stamp, raw_data = line.split(b'\t', 1)
                        stamp = int(raw_stamp)
                        if stamp < first_step:
                            continue
                        if stamp > last_step:
                            break
                        fields = raw_data.rstrip(b'\n').split(b'\t')
                        feedback = int(fields[0])
                        if stamp % self.step or stamp < expected or feedback < 0 or len(fields) % 3 != 1:
                            raise ValueError('invalid physics step')
                        forces = {}
                        for offset in range(1, len(fields), 3):
                            left, right = (value.decode() for value in fields[offset:offset+2])
                            force = float(fields[offset+2])
                            if left >= right or (left, right) in forces or not math.isfinite(force) or force < 0:
                                raise ValueError('invalid contact pair or force')
                            forces[(left, right)] = force
                    except (ValueError, UnicodeError):
                        parse_errors += 1
                        tracker.streaks.clear()
                        continue
                    if expected != stamp and first_missing is None:
                        first_missing = expected
                    tracker.observe(stamp, forces)
                    expected = stamp + self.step
                    frames += 1
                    feedback_frames += feedback > 0
                    if stamp == last_step:
                        break
        except (OSError, ValueError) as exc:
            error = str(exc)
        if expected <= last_step and first_missing is None:
            first_missing = expected
        result = tracker.report(end)
        complete = result['complete'] and not parse_errors and not error and feedback_frames > 0
        result.update(
            source='gzserver_world_update_end', complete=bool(complete),
            status='violation' if result['violations'] else ('clear' if complete else 'unverified'),
            first_missing_step_ns=first_missing, frames=frames,
            missing_frames=(last_step - first_step) // self.step + 1 - frames,
            robot_force_feedback_frames=feedback_frames, parse_errors=parse_errors, error=error,
        )
        return result


if __name__ == '__main__':
    from evaluate import ContactTracker, STEP_NS

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('journal')
    parser.add_argument('--world', choices=('course_w10', 'course_w20'), required=True)
    parser.add_argument('--start-ns', type=int, required=True)
    parser.add_argument('--end-ns', type=int, required=True)
    args = parser.parse_args()
    if not 0 <= args.start_ns <= args.end_ns:
        parser.error('expected 0 <= start-ns <= end-ns')
    journal = ContactJournal(args.journal, args.world, ContactTracker, STEP_NS)
    journal.start(args.start_ns)
    print(json.dumps(journal.report(args.end_ns)))
