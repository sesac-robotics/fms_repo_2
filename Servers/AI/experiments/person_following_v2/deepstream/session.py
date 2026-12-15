"""Linux task runtime session lease; hold until producer and receiver close."""
import fcntl
import os
from pathlib import Path
import tempfile


class Session:
    def __init__(self, path):
        path = Path(path)
        self.file = open(str(path) + '.lock', 'a+')
        try:
            fcntl.flock(self.file, fcntl.LOCK_EX | fcntl.LOCK_NB)
            value = path.read_text().strip() if path.exists() else ''
            if path.exists() and not value:
                raise ValueError('Corrupt epoch file')
            self.epoch = int(value) + 1 if value else 1
            if not 0 < self.epoch < 2**64:
                raise ValueError('Epoch exhausted')
            descriptor, temporary = tempfile.mkstemp(dir=path.parent, prefix=path.name+'.')
            with os.fdopen(descriptor, 'w') as counter:
                counter.write(str(self.epoch))
                counter.flush()
                os.fsync(counter.fileno())
            os.replace(temporary, path)
            directory = os.open(path.parent, os.O_DIRECTORY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
        except BaseException:
            self.file.close()
            raise

    def close(self):
        self.file.close()


class OperatorLock:
    def __init__(self, target_id, track_id, generation):
        if any(type(x) is not int or x < 0 for x in (target_id, track_id, generation)):
            raise ValueError('Operator lock identifiers required')
        self.target_id, self.track_id, self.generation = target_id, track_id, generation
        self.retired = False

    def retire(self):
        # Tracker restart/disappearance requires explicit new operator generation.
        self.retired = True
