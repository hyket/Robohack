"""Read one completed attempt from ordered /aruco/attempt_ids snapshots."""


def completed_attempt(snapshots):
    attempt = None
    ids = set()
    finished = False
    for snapshot in snapshots:
        number = snapshot['attempt']
        active = snapshot['active']
        markers = snapshot['ids']
        if type(number) is not int or number < 1 or type(active) is not bool:
            raise ValueError('Invalid ArUco attempt number or status')
        if not isinstance(markers, list) or any(type(i) is not int or i < 0 for i in markers):
            raise ValueError('Invalid ArUco marker IDs')
        current = set(markers)
        if attempt is None:
            if not active:
                # A transient-local subscription can receive the previous final snapshot.
                continue
            if current:
                raise ValueError('Recording started after the first detections')
            attempt = number
        elif finished or number != attempt:
            raise ValueError('Expected exactly one attempt in the recording')
        elif active and not current:
            raise ValueError('Repeated attempt start')
        if not ids.issubset(current):
            raise ValueError('Marker IDs disappeared during the attempt')
        finished = not active
        ids = current

    if not finished:
        raise ValueError('Missing start or finish of the ArUco attempt')
    return attempt, sorted(ids)
