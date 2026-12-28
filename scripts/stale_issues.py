#!/usr/bin/env python3
"""Mark open issues that stop moving, and close them if nothing happens after the mark.

An issue with no activity for 30 days gets the `stale` label and one comment,
addressed to its reporter, with the date it will be closed. If there is still
no activity on that date, 30 days later, it is closed as not planned. Any activity
after the mark removes the label, and the count starts again.

Activity is any event on the issue's timeline, an edit of the issue or of a
comment, and a mention in a pull request or in another issue. GitHub does not
change an issue's `updated_at` for a mention, so actions/stale, which reads only
that date, would mark an issue that a pull request is working on. A pull request
that mentions the issue counts until it is closed: its own last update is
activity while it is open, and its close or merge is activity after that.
The `stale` label and this script's own comments are not activity. Neither are
the `mentioned` and `subscribed` events GitHub adds when a comment names a
person: the comment itself counts, and this script's comment names the reporter.

Everything is read before anything is written, and a failed or incomplete read
fails the run, so it cannot lead to a mark or a close.

Runs in .github/workflows/stale.yml, with GH_TOKEN and GH_REPO from the environment.
The same script is in open-astro/AlpacaBridge and open-astro/openastro-ara.

Usage: [--dry-run | --self-test]
"""
import argparse
import json
import subprocess
import sys
from datetime import datetime, timedelta, timezone

LABEL = "stale"
EXEMPT = {"p1", "p2", "on hold", "testing", "safe-to-review"}
STALE_AFTER = timedelta(days=30)
CLOSE_AFTER = timedelta(days=30)
# Issues changed per run; the rest waits for the next daily run.
MAX_CHANGES = 30
BOT = "github-actions[bot]"
MARKER = "<!-- stale-issues -->"
MARK_TEXT = """This issue has had no activity for 30 days, so it is now marked stale. It will be closed on {date} if \
nothing happens before then. If it still matters, a comment here is enough to keep it open. An edit, a label change, \
or a mention in a pull request or another issue also keeps it open.

""" + MARKER
CLOSE_TEXT = """Closed after 30 days marked stale with no activity. If it still matters, comment here to have it \
reopened, or open a new issue that links this one.

""" + MARKER
QUERY = """query($owner: String!, $name: String!, $endCursor: String) {
  repository(owner: $owner, name: $name) {
    label(name: "stale") { name }
    issues(states: OPEN, first: 100, after: $endCursor, orderBy: {field: CREATED_AT, direction: ASC}) {
      totalCount
      pageInfo { hasNextPage endCursor }
      nodes { number createdAt updatedAt lastEditedAt author { __typename login } labels(first: 100) { nodes { name } } }
    }
  }
}"""


def run_gh(*args):
    """The output of a gh call; a failed call raises, with gh's own message in the log."""
    return subprocess.run(["gh", *args], check=True, stdout=subprocess.PIPE, text=True).stdout


def date(text):
    return datetime.fromisoformat(text.replace("Z", "+00:00"))


def open_issues(gh):
    """(the open issues, whether the repository has the stale label)."""
    pages = [p["data"]["repository"] for p in json.loads(
        gh("api", "graphql", "--paginate", "--slurp", "-F", "owner={owner}", "-F", "name={repo}", "-f", "query=" + QUERY))]
    issues = [i for p in pages for i in p["issues"]["nodes"]]
    if len(issues) < pages[0]["issues"]["totalCount"]:
        raise RuntimeError("read %d of %d open issues" % (len(issues), pages[0]["issues"]["totalCount"]))
    return issues, pages[0]["label"] is not None


def timeline(gh, number):
    pages = json.loads(gh("api", "--paginate", "--slurp", "repos/{owner}/{repo}/issues/%d/timeline?per_page=100" % number))
    return [event for page in pages for event in page]


def activity(issue, events):
    """((date, what) of the last activity, date of the last stale mark or None)."""
    seen = [(date(issue["createdAt"]), "opened")]
    if issue["lastEditedAt"]:
        seen.append((date(issue["lastEditedAt"]), "edited"))
    marked = None
    for e in events:
        kind, when, what = e["event"], date(e["created_at"]), e["event"]
        if kind in ("mentioned", "subscribed"):
            continue
        by_bot = (e.get("actor") or {}).get("login") == BOT
        if kind in ("labeled", "unlabeled") and e["label"]["name"].lower() == LABEL:
            if kind == "labeled":
                marked = when
                continue
            if by_bot:
                continue
        elif kind == "commented":
            if by_bot and MARKER in e["body"]:
                continue
            when = max(when, date(e["updated_at"]))
        elif kind == "cross-referenced":
            source = (e.get("source") or {}).get("issue") or {}
            what = "mentioned in #%s" % source.get("number")
            if source.get("pull_request"):
                when = max(when, date(source["closed_at"] or source["updated_at"]))
        seen.append((when, what))
    return max(seen), marked


def decide(labels, last, marked, now):
    """'mark', 'unmark', 'close' or 'keep'. `marked` is None for an issue without the stale label."""
    idle = now - last
    if marked and (last > marked or idle < STALE_AFTER):
        return "unmark"
    if EXEMPT & {name.lower() for name in labels} or idle < STALE_AFTER:
        return "keep"
    if not marked:
        return "mark"
    # Whole dates, so that the issue closes on the date its comment gives.
    if now.date() - marked.date() >= CLOSE_AFTER and now.date() - last.date() >= STALE_AFTER + CLOSE_AFTER:
        return "close"
    return "keep"


def mark_text(author, now):
    """The comment for a mark made at `now`; it names the reporter, unless that is a bot or a deleted account."""
    text = MARK_TEXT.format(date=(now + CLOSE_AFTER).date())
    return "@%s %s" % (author["login"], text) if author and author["__typename"] == "User" else text


def plan(gh, now):
    """([(action, issue)] with unmarks first, whether the stale label exists)."""
    issues, have_label = open_issues(gh)
    actions = []
    for issue in issues:
        labels = [n["name"] for n in issue["labels"]["nodes"]]
        is_marked = LABEL in (name.lower() for name in labels)
        # An unmarked issue that was updated lately or is exempt needs no timeline.
        if not is_marked and decide(labels, date(issue["updatedAt"]), None, now) == "keep":
            continue
        (last, what), marked = activity(issue, timeline(gh, issue["number"]))
        if is_marked and not marked:
            raise RuntimeError("#%d has the stale label but its timeline does not show it" % issue["number"])
        action = decide(labels, last, marked if is_marked else None, now)
        print("- %s #%d: last activity %s (%s)" % (action, issue["number"], last.date(), what))
        if action != "keep":
            actions.append((action, issue))
    print("%d open issues read" % len(issues))
    return sorted(actions, key=lambda a: ("unmark", "close", "mark").index(a[0])), have_label


def apply(gh, actions, have_label, now):
    if not have_label and any(action == "mark" for action, _ in actions):
        gh("label", "create", LABEL, "--color", "cfd3d7", "--description", "No activity; closes unless something happens")
    for action, issue in actions[:MAX_CHANGES]:
        n = str(issue["number"])
        if action == "unmark":
            gh("issue", "edit", n, "--remove-label", LABEL)
        elif action == "close":
            gh("issue", "close", n, "--reason", "not planned", "--comment", CLOSE_TEXT)
        else:
            # Comment first: if the second call fails, no issue is marked without a warning.
            gh("issue", "comment", n, "--body", mark_text(issue["author"], now))
            gh("issue", "edit", n, "--add-label", LABEL)


def run(gh, now, dry_run):
    actions, have_label = plan(gh, now)
    print("%d to change, at most %d in one run" % (len(actions), MAX_CHANGES))
    if dry_run:
        print("DRY RUN: nothing was changed")
    else:
        apply(gh, actions, have_label, now)


def self_test():
    now = datetime(2026, 12, 28, tzinfo=timezone.utc)
    bad = []

    def ago(days):
        return (now - timedelta(days=days)).strftime("%Y-%m-%dT%H:%M:%SZ")

    def event(kind, days, by="someone", **fields):
        return {"event": kind, "created_at": ago(days), "actor": {"login": by}, **fields}

    def comment(days, by="someone", body="text", edited=None):
        return event("commented", days, by, body=body, updated_at=ago(days if edited is None else edited))

    def label(kind, days, name=LABEL, by=BOT):
        return event(kind, days, by, label={"name": name})

    def mention(days, pull=True, updated=0, closed=None):
        source = {"number": 9, "updated_at": ago(updated), "closed_at": None if closed is None else ago(closed)}
        if pull:
            source["pull_request"] = {"url": "u"}
        return event("cross-referenced", days, source={"issue": source})

    class FakeGh:
        """One open issue #1, opened 200 days ago; `fail` is the call number that raises."""

        def __init__(self, events, labels=(), updated=40, edited=None, have_label=True, total=1, fail=None,
                     author=("User", "reporter")):
            self.pages = [events[i:i + 100] for i in range(0, len(events), 100)] or [[]]
            self.issue = {"number": 1, "createdAt": ago(200), "updatedAt": ago(updated),
                          "lastEditedAt": None if edited is None else ago(edited),
                          "author": author and dict(zip(("__typename", "login"), author)),
                          "labels": {"nodes": [{"name": n} for n in labels]}}
            self.have_label, self.total, self.fail = have_label, total, fail
            self.reads, self.writes, self.texts = [], [], []

        def __call__(self, *args):
            if args[0] != "api":
                self.texts += [args[i + 1] for i, a in enumerate(args) if a in ("--body", "--comment")]
                self.writes.append(args[:2] + args[3:4] if args[0] == "issue" else args[:2])
                return ""
            self.reads.append(args)
            if len(self.reads) == self.fail:
                raise subprocess.CalledProcessError(1, "gh")
            if args[1] == "graphql":
                return json.dumps([{"data": {"repository": {
                    "label": {"name": LABEL} if self.have_label else None,
                    "issues": {"totalCount": self.total, "nodes": [self.issue]}}}}])
            return json.dumps(self.pages)

    mark = [("issue", "comment", "--body"), ("issue", "edit", "--add-label")]
    unmark = [("issue", "edit", "--remove-label")]
    close = [("issue", "close", "--reason")]
    # The mark this script made 31 days ago, with the events GitHub adds for the reporter's name in it.
    own = [comment(31, BOT, "@reporter " + MARK_TEXT), label("labeled", 31), event("mentioned", 30.9, "reporter"),
           event("subscribed", 30.9, "reporter")]
    for name, gh, want in [
        ("idle and unmentioned", FakeGh([comment(40)]), mark),
        ("idle for 29 days", FakeGh([comment(29)]), []),
        ("updated lately, no timeline read", FakeGh([], updated=5), []),
        ("mentioned lately in a merged pull request", FakeGh([mention(10, closed=9)]), []),
        ("mentioned lately in another issue", FakeGh([mention(10, pull=False)]), []),
        ("old mention in an issue that still moves", FakeGh([mention(50, pull=False, updated=1)]), mark),
        ("old mention in an open pull request that moves", FakeGh([mention(50, updated=1)]), []),
        ("old mention in an open pull request that stopped", FakeGh([mention(50, updated=45)]), mark),
        ("old mention in a pull request merged lately", FakeGh([mention(50, closed=3)]), []),
        ("a closed pull request updated by a lock does not count", FakeGh([mention(50, updated=1, closed=45)]), mark),
        ("an old comment edited lately", FakeGh([comment(50, edited=2)]), []),
        ("the label is made when missing", FakeGh([], have_label=False), [("label", "create")] + mark),
        ("exempt label", FakeGh([], labels=["P2"]), []),
        ("exempt label, other case", FakeGh([], labels=["On Hold"]), []),
        ("another label is not exempt", FakeGh([], labels=["ready-for-agent"]), mark),
        ("a later page of the timeline counts", FakeGh([comment(60)] * 250 + [comment(2)]), []),
        ("closed 30 days after the mark", FakeGh([comment(70)] + own, [LABEL]), close),
        ("closed on the date the comment gives, some hours early",
         FakeGh([label("labeled", 29.5), comment(59.5)], [LABEL]), close),
        ("not closed 29 days after the mark", FakeGh([label("labeled", 29)], [LABEL]), []),
        ("not closed before 60 days without activity",
         FakeGh([comment(45), label("labeled", 31, by="someone")], [LABEL]), []),
        ("a mark by hand on a moving issue", FakeGh([comment(5), label("labeled", 3, by="someone")], [LABEL]), unmark),
        ("comment after the mark", FakeGh(own + [comment(1)], [LABEL], updated=1), unmark),
        ("a person quotes the marker", FakeGh(own + [comment(1, body=MARKER)], [LABEL]), unmark),
        ("another workflow comments", FakeGh(own + [comment(1, BOT)], [LABEL]), unmark),
        ("mention after the mark", FakeGh(own + [mention(2, closed=1)], [LABEL]), unmark),
        ("label change after the mark", FakeGh(own + [label("labeled", 1, "P3", "someone")], [LABEL]), unmark),
        ("exempt label after the mark", FakeGh(own + [label("labeled", 1, "P1", "someone")], [LABEL, "P1"]), unmark),
        ("issue edited after the mark", FakeGh(own, [LABEL], edited=1), unmark),
        ("reopened after a close", FakeGh(own + [event("closed", 1, BOT), event("reopened", 0)], [LABEL]), unmark),
        ("activity after the mark that no run saw", FakeGh([label("labeled", 80), comment(70)], [LABEL]), unmark),
        ("the script's own unmark is not activity",
         FakeGh([comment(35), label("labeled", 34), label("unlabeled", 1)]), mark),
        ("a person's unmark is activity", FakeGh(own + [label("unlabeled", 1, by="someone")]), []),
        ("the second mark is the one that counts",
         FakeGh([label("labeled", 150), label("unlabeled", 120), label("labeled", 20)], [LABEL]), []),
    ]:
        run(gh, now, dry_run=False)
        if gh.writes != want:
            bad.append("FAIL %s: got %r, want %r" % (name, gh.writes, want))
        if any("--paginate" not in read for read in gh.reads):
            bad.append("FAIL %s: a read without --paginate" % name)

    gh = FakeGh([])
    run(gh, now, dry_run=True)
    if gh.writes:
        bad.append("FAIL dry run wrote %r" % gh.writes)

    for name, gh in [
        ("the issue list fails", FakeGh([], fail=1)),
        ("a timeline fails", FakeGh([], fail=2)),
        ("the issue list is short", FakeGh([], total=2)),
        ("a marked issue's timeline has no mark", FakeGh([], labels=[LABEL])),
    ]:
        try:
            run(gh, now, dry_run=False)
            bad.append("FAIL %s: the run passed" % name)
        except (subprocess.CalledProcessError, RuntimeError):
            pass
        if gh.writes:
            bad.append("FAIL %s: wrote %r" % (name, gh.writes))

    for name, author, start in [
        ("a person", ("User", "reporter"), "@reporter This issue has had no activity for 30 days"),
        ("a bot", ("Bot", "github-actions"), "This issue has had no activity for 30 days"),
        ("a deleted account", None, "This issue has had no activity for 30 days"),
    ]:
        gh = FakeGh([], author=author)
        run(gh, now, dry_run=False)
        text = gh.texts[0]
        if len(gh.texts) != 1 or not text.startswith(start) or "closed on 2027-01-27 if" not in text or MARKER not in text:
            bad.append("FAIL the comment for %s: %r" % (name, gh.texts))

    gh = FakeGh([])
    apply(gh, [("mark", gh.issue)] * 100, True, now)
    if len(gh.writes) != MAX_CHANGES * len(mark):
        bad.append("FAIL the limit per run: %d writes" % len(gh.writes))

    print("\n".join(bad) or "stale issues self-test: all cases passed")
    return 1 if bad else 0


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--dry-run", action="store_true", help="read and decide, change nothing")
    p.add_argument("--self-test", action="store_true")
    args = p.parse_args()
    if args.self_test:
        return self_test()
    run(run_gh, datetime.now(timezone.utc), args.dry_run)
    return 0


if __name__ == "__main__":
    sys.exit(main())
