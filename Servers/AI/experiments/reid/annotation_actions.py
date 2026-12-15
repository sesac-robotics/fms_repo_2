"""Store an undo history alongside the existing annotation CSV files."""
import json
from uuid import uuid4

from common import LABEL_FIELDS, read_csv, write_csv, write_json

FILES = {
    "labels": ("identity_annotations.csv", LABEL_FIELDS),
    "groups": ("review_group_overrides.csv", ("crop_id", "review_group")),
}


class ReviewHistory:
    def __init__(self, dataset):
        self.dataset = dataset
        self.path = dataset / "review_action_history.json"
        self.state = json.loads(self.path.read_text(encoding="utf-8")) if self.path.is_file() else {
            "actions": [], "pending": None}
        self.recover()

    def rows(self, kind):
        name, fields = FILES[kind]
        path = self.dataset / name
        if not path.is_file():
            return {}
        return {row["crop_id"]: {field: row.get(field) or "" for field in fields} for row in read_csv(path)}

    @staticmethod
    def patch(rows, changes):
        for key, value in changes.items():
            if value is None:
                rows.pop(key, None)
            else:
                rows[key] = value

    @staticmethod
    def slice(rows, keys):
        return {key: rows.get(key) for key in keys}

    def save_history(self, state):
        write_json(self.path, state)
        self.state = state

    def finish(self, action, applied):
        actions = self.state["actions"]
        if applied:
            if action["undo_of"]:
                actions = [item for item in actions if item["id"] != action["undo_of"]]
            else:
                actions = actions + [action]
        self.save_history({"actions": actions, "pending": None})

    def recover(self):
        pending = self.state["pending"]
        if pending is None:
            return
        current = self.slice(self.rows(pending["kind"]), pending["after"])
        if current not in (pending["before"], pending["after"]):
            raise ValueError("Review CSV changed while a save was pending. Restore the CSV before continuing.")
        self.finish(pending, current == pending["after"])

    def heads(self):
        return {action["video"]: {"id": action["id"], "kind": action["kind"],
                                  "description": action["description"]}
                for action in self.state["actions"]}

    def commit(self, video, kind, changes, description, undo_of=None):
        self.recover()
        rows = self.rows(kind)
        changes = {key: value for key, value in changes.items() if rows.get(key) != value}
        if not changes:
            return {}
        action = {"id": uuid4().hex, "video": video, "kind": kind, "description": description,
                  "before": self.slice(rows, changes), "after": changes, "undo_of": undo_of}
        self.save_history({"actions": self.state["actions"], "pending": action})
        self.patch(rows, changes)
        file, fields = FILES[kind]
        write_csv(self.dataset / file, rows.values(), fields)
        self.finish(action, applied=True)
        return changes

    def undo(self, video, action_id):
        self.recover()
        action = next((a for a in reversed(self.state["actions"]) if a["video"] == video), None)
        if action is None or action["id"] != action_id:
            raise ValueError("실행 취소 기록이 바뀌었습니다. 화면을 새로 불러오세요.")
        if self.slice(self.rows(action["kind"]), action["after"]) != action["after"]:
            raise ValueError("CSV가 외부에서 바뀌었습니다. 해당 변경은 실행 취소할 수 없습니다.")
        after = self.commit(video, action["kind"], action["before"], action["description"], undo_of=action_id)
        return action["kind"], after
