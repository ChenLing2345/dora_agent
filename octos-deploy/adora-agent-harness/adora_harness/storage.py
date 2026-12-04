"""Durable operation journal. A lost reply is UNKNOWN, never permission to replay."""
import json
import sqlite3
import time
from contextlib import contextmanager
from pathlib import Path
from .contracts import canonical, digest


class Journal:
    def __init__(self, path):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.db = sqlite3.connect(self.path, timeout=10, check_same_thread=False)
        self.db.row_factory = sqlite3.Row
        self.db.executescript('''
        PRAGMA journal_mode=WAL; PRAGMA synchronous=FULL;
        CREATE TABLE IF NOT EXISTS missions(id TEXT PRIMARY KEY, fingerprint TEXT, spec TEXT, created REAL);
        CREATE TABLE IF NOT EXISTS operations(id TEXT PRIMARY KEY, mission TEXT, payload TEXT, status TEXT, result TEXT);
        CREATE TABLE IF NOT EXISTS events(seq INTEGER PRIMARY KEY, mission TEXT, at REAL, kind TEXT, payload TEXT);
        CREATE TABLE IF NOT EXISTS control(mission TEXT PRIMARY KEY, stopped INTEGER NOT NULL DEFAULT 0);
        ''')
        self.db.commit()

    def bind(self, mission):
        spec = canonical(mission.dump())
        old = self.db.execute("SELECT fingerprint FROM missions WHERE id=?", (mission.id,)).fetchone()
        if old and old[0] != digest(mission.dump()):
            raise ValueError("mission id already belongs to a different goal/configuration")
        with self.db:
            self.db.execute("INSERT OR IGNORE INTO missions VALUES(?,?,?,?)", (mission.id, digest(mission.dump()), spec, time.time()))
            self.db.execute("INSERT OR IGNORE INTO control VALUES(?,0)", (mission.id,))

    def mission(self, identity):
        row = self.db.execute("SELECT spec FROM missions WHERE id=?", (identity,)).fetchone()
        if not row:
            raise KeyError(identity)
        return json.loads(row[0])

    def created(self, identity):
        return self.db.execute("SELECT created FROM missions WHERE id=?", (identity,)).fetchone()[0]

    def event(self, mission, kind, payload):
        with self.db:
            self.db.execute("INSERT INTO events(mission,at,kind,payload) VALUES(?,?,?,?)", (mission, time.time(), kind, canonical(payload)))

    def events(self, mission, limit=None):
        rows = self.db.execute("SELECT * FROM events WHERE mission=? ORDER BY seq DESC LIMIT ?", (mission, limit if limit is not None else -1)).fetchall()
        return [{**dict(r), "payload": json.loads(r["payload"])} for r in reversed(rows)]

    def prepare(self, operation):
        old = self.operation(operation["id"])
        if old:
            # timestamps may differ when a checkpoint is replayed; identity/intent cannot.
            for key in ("mission", "kind", "step", "tool", "args"):
                if old[key] != operation[key]:
                    raise ValueError("operation id reused for a different action")
            return old
        with self.db:
            self.db.execute("INSERT INTO operations VALUES(?,?,?,?,NULL)", (operation["id"], operation["mission"], canonical(operation), "PREPARED"))
        return self.operation(operation["id"])

    def operation(self, identity):
        row = self.db.execute("SELECT payload,status,result FROM operations WHERE id=?", (identity,)).fetchone()
        if not row:
            return None
        return {**json.loads(row[0]), "status": row[1], "result": json.loads(row[2]) if row[2] else None}

    def claim(self, identity):
        with self.db:
            return self.db.execute("UPDATE operations SET status='RUNNING' WHERE id=? AND status='PREPARED'", (identity,)).rowcount == 1

    def finish(self, identity, status, result):
        encoded = canonical(result)  # fail before altering the journal
        with self.db:
            self.db.execute("UPDATE operations SET status=?,result=? WHERE id=?", (status, encoded, identity))

    def stop_requested(self, mission):
        row = self.db.execute("SELECT stopped FROM control WHERE mission=?", (mission,)).fetchone()
        return bool(row and row[0])

    def has_dispatched(self, mission):
        return self.db.execute("SELECT 1 FROM operations WHERE mission=? AND status!='PREPARED' LIMIT 1",(mission,)).fetchone() is not None

    def request_stop(self, mission):
        with self.db:
            self.db.execute("INSERT INTO control VALUES(?,1) ON CONFLICT(mission) DO UPDATE SET stopped=1", (mission,))

    def clear_stop(self, mission):
        with self.db:
            self.db.execute("UPDATE control SET stopped=0 WHERE mission=?", (mission,))

    def close(self):
        self.db.close()


@contextmanager
def robot_lock(directory, robot_id):
    import fcntl
    p = Path(directory) / ("robot-" + digest(robot_id)[:20] + ".lock")
    p.parent.mkdir(parents=True, exist_ok=True)
    with p.open("a") as f:
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("another harness owns this robot") from exc
        try:
            yield
        finally:
            fcntl.flock(f, fcntl.LOCK_UN)
