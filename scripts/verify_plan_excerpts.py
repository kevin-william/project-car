"""Verify that task excerpts are literal sections of their referenced plans."""

import re
from pathlib import Path


def main():
    root = Path(__file__).resolve().parents[1]
    checked = 0
    failures = []
    for task in sorted((root / "docs/epico-01").glob("E01-T*.md")):
        text = task.read_text(encoding="utf-8")
        reference = re.search(r"Plano: \[[^\]]+\]\(([^)]+)\)", text)
        excerpt = re.search(
            r"<!-- PLAN_EXCERPT_START -->\s*````text\n(.*?)\n````\s*<!-- PLAN_EXCERPT_END -->",
            text, re.S,
        )
        if not reference or not excerpt:
            failures.append(f"{task.name}: missing plan reference or excerpt")
            continue
        plan = (task.parent / reference.group(1)).read_text(encoding="utf-8")
        if excerpt.group(1) not in plan:
            failures.append(f"{task.name}: excerpt differs from plan")
        checked += 1
    for failure in failures:
        print(failure)
    print(f"Checked {checked} task excerpts; {len(failures)} failures.")
    return int(bool(failures) or checked == 0)


if __name__ == "__main__":
    raise SystemExit(main())
