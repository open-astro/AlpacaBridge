#!/usr/bin/env python3
"""Require the PR body to follow .github/PULL_REQUEST_TEMPLATE.md.

GitHub fills the template in only when a PR is opened from the web compare
page with an empty body. A body passed up front (`gh pr create --body`, the
API, an agent) skips it, so the template's sections went missing on PRs that
were otherwise complete.

The rules are read from the template itself, so editing the template changes
the check with no edit here:

  * Every `## <Heading>` of the template appears in the body (case and
    surrounding spaces ignored; order not checked).
  * A section whose template comment offers `<Keyword> #123` links (Linked
    Issues) holds one of those keywords with an issue or pull request number
    (`#N`, `open-astro/AlpacaBridge#N` or a github.com/open-astro/AlpacaBridge
    issues/pull URL), or every
    bold label of one `<Kind>: **Label**  **Label**` line of that comment,
    each followed by content. "Part of #N" is not a link.
  * The `## Verification` section holds a fenced code block or an inline code
    span with a space in it (a command such as `ctest -R x`): prose alone
    does not tell a reviewer what to run.
  * In the `## Falsified by` section a `None` line (no test case added or
    renamed) carries a reason of at least two words after it, such as
    `- None: docs-only change`; a bare `None` fails. The case lines themselves
    are checked by check_falsified_by.py. A trailing colon on a heading is
    ignored (`## Falsified by:` is that section).
  * Every other section holds at least one line of its own: not blank, not a
    bare `-` or `>` marker, and not a line copied unchanged from the template's
    placeholder text in that section.
  * Sections the template does not have (an old `## Checklist`, for
    example) are allowed and not checked.

HTML comments are ignored on both sides, and `## ` lines inside fenced code
blocks are not headings. The script checks shape, not quality; review reads
the content.

The PR body is read from the PR_BODY environment variable (or --body-file),
never from a command line, because it is untrusted text.

Usage:
    check_pr_template.py [--body-file FILE] [--template FILE]
    check_pr_template.py --self-test
"""

import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TEMPLATE = os.path.join(ROOT, ".github", "PULL_REQUEST_TEMPLATE.md")


COMMENT_RE = re.compile(r"<!--.*?-->", re.S)
HEADING_RE = re.compile(r"^##\s+(.+?)\s*$")
FENCE_RE = re.compile(r"^\s*(```|~~~)")
FILLER_RE = re.compile(r"^[->*\s]*$")
KEYWORD_RE = re.compile(r"`([A-Za-z]+) #\d+`")
LABEL_LINE_RE = re.compile(r"^\s*(\w+):\s+((?:\*\*[^*]+\*\*\s*)+)$", re.M)
LABEL_RE = re.compile(r"\*\*([^*]+)\*\*")
LINK_TARGET = r"(?:#\d+|open-astro/AlpacaBridge#\d+|https://github\.com/open-astro/AlpacaBridge/(?:issues|pull)/\d+)"
PART_OF_RE = re.compile(r"\bpart of #\d+", re.I)
CODE_SPAN_RE = re.compile(r"`([^`\n]+)`")
COMMAND_SECTIONS = ("verification",)
# "None" alone says nothing; these sections need the reason after it
REASON_SECTIONS = ("falsified by",)
NONE_LINE_RE = re.compile(r"^(?:[-*]\s*)?none\b[\s:.,;-]*(.*)$", re.I)


def sections(text):
    """Return [(normalized heading, display heading, lines)] for each `## ` section."""
    text = COMMENT_RE.sub("", text.replace("\r\n", "\n"))
    out = []
    in_fence = False
    for line in text.split("\n"):
        if FENCE_RE.match(line):
            in_fence = not in_fence
        m = None if in_fence else HEADING_RE.match(line)
        if m:
            title = m.group(1)
            out.append((norm(title), title, []))
        elif out:
            out[-1][2].append(line.strip())
    return out


def norm(text):
    # a trailing colon is dropped: check_falsified_by.py accepts "## Falsified by:"
    return " ".join(text.lower().split()).rstrip(":").rstrip()


def section_comments(template):
    """Return {normalized heading: the raw text of that section, comments kept}."""
    parts = re.split(r"(?m)^##\s+(.+?)\s*$", template.replace("\r\n", "\n"))
    return {norm(parts[i]): parts[i + 1] for i in range(1, len(parts) - 1, 2)}


def link_problem(title, lines, raw):
    """Linked Issues rule; None when the section links or describes an issue."""
    keywords = KEYWORD_RE.findall(raw)
    groups = [(kind, LABEL_RE.findall(labels)) for kind, labels in LABEL_LINE_RE.findall(raw)]
    text = "\n".join(lines)
    if re.search(r"\b(?:%s)\b:?\s+%s" % ("|".join(keywords), LINK_TARGET), text, re.I):
        return None
    for _, labels in groups:
        if all(label_content(lines, label, labels) for label in labels):
            return None
    links = ", ".join("`%s #N`" % k for k in keywords)
    msg = ("section '## %s' links no issue: add %s (the keyword may also take open-astro/AlpacaBridge#N"
           " or a github.com/open-astro/AlpacaBridge issue or pull URL)" % (title, links))
    if PART_OF_RE.search(text):
        msg += "; 'Part of #N' is not a link, write 'Refs #N'"
    for kind, labels in groups:
        msg += "; or, with no issue, a %s description under %s, each with content" % (
            kind.lower(), " ".join("**%s**" % l for l in labels))
    return msg


def label_content(lines, label, labels):
    """True when the bold label appears and real text follows it before the next label."""
    marks = ["**%s**" % l for l in labels]
    mark = "**%s**" % label
    for i, line in enumerate(lines):
        if mark in line:
            rest = [line.split(mark, 1)[1]]
            for nxt in lines[i + 1:]:
                if any(m in nxt for m in marks):
                    break
                rest.append(nxt)
            return any(not FILLER_RE.match(r) for r in rest)
    return False


def has_command(lines):
    """True when the lines hold a non-empty fenced block or an inline command."""
    in_fence = False
    for line in lines:
        if FENCE_RE.match(line):
            in_fence = not in_fence
        elif in_fence and line:
            return True
        elif any(" " in span.strip() for span in CODE_SPAN_RE.findall(line)):
            return True
    return False


def check(body, template):
    """Return the template violations of one PR body."""
    if not body.strip():
        return ["the PR body is empty"]
    found = {}
    for key, _, lines in sections(body):
        found.setdefault(key, lines)
    errors = []
    raws = section_comments(template)
    for key, title, tlines in sections(template):
        # "A or B" offers a choice, so the body may name either path on its own
        names = [key] + key.split(" or ") if " or " in key else [key]
        hit = next((n for n in names if n in found), None)
        if hit is None:
            errors.append("missing section '## %s'" % title)
            continue
        lines = found[hit]
        placeholders = {t for t in tlines if t}
        own = [line for line in lines if not FILLER_RE.match(line) and line not in placeholders]
        if not own:
            errors.append("section '## %s' is empty or holds only the template's placeholder text" % title)
            continue
        raw = raws.get(key, "")
        if KEYWORD_RE.search(raw):
            problem = link_problem(title, own, raw)
            if problem:
                errors.append(problem)
        if key in REASON_SECTIONS and any(
                (m := NONE_LINE_RE.match(line)) and len(m.group(1).split()) < 2 for line in own):
            errors.append("section '## %s' says None with no reason: write the reason after it, for example"
                          " `- None: docs-only change`" % title)
        if key in COMMAND_SECTIONS and not has_command(lines):
            errors.append("section '## %s' has no command: add the exact commands you ran, as a fenced"
                          " code block (with their output) or inline code such as `ctest -R <test>`" % title)
    return errors


def main(argv):
    body_file = None
    template = TEMPLATE
    args = iter(argv)
    for arg in args:
        if arg == "--body-file":
            body_file = next(args, None)
        elif arg == "--template":
            template = next(args, None)
        else:
            template = None
        if template is None:
            print("usage: check_pr_template.py [--body-file FILE] [--template FILE] | --self-test", file=sys.stderr)
            return 2
    if body_file:
        with open(body_file, encoding="utf-8") as f:
            body = f.read()
    else:
        body = os.environ.get("PR_BODY", "")
    with open(template, encoding="utf-8") as f:
        template_text = f.read()
    errors = check(body, template_text)
    for e in errors:
        print("pr-template: " + e)
    if errors:
        print("Fill in the PR body from .github/PULL_REQUEST_TEMPLATE.md (%d problem(s))." % len(errors))
        return 1
    print("PR body follows the template.")
    return 0


def self_test():
    failures = []

    def expect(cond, msg):
        if not cond:
            failures.append(msg)

    with open(TEMPLATE, encoding="utf-8") as f:
        real = f.read()
    tpl = (
        "<!-- top note -->\n## Thinking Path\n<!-- say why -->\n> - Project line\n> - [placeholder]\n\n"
        "## What Changed\n\n-\n"
    )
    good = (
        "## Thinking Path\n> - Project line\n> - The real reason\n\n"
        "## What Changed\n- `a.py`: did a thing\n"
    )
    expect(check(good, tpl) == [], "filled body rejected: %r" % check(good, tpl))
    expect(check(good.replace("\n", "\r\n"), tpl) == [], "CRLF body rejected")
    expect(check(good.replace("## What Changed", "##  what changed "), tpl) == [], "heading case or spacing rejected")
    expect(len(check(tpl, tpl)) == 2, "unfilled template: expected 2 problems, got %r" % check(tpl, tpl))
    expect(any("Thinking Path" in e for e in check(good.replace("> - The real reason\n", ""), tpl)),
           "section holding only template lines accepted")
    expect(any("What Changed" in e for e in check(good.replace("- `a.py`: did a thing", "-"), tpl)),
           "section holding only a bare '-' accepted")
    expect(any("What Changed" in e for e in check(good.replace("- `a.py`: did a thing", "<!-- x -->"), tpl)),
           "section holding only a comment accepted")
    expect(any("missing" in e and "What Changed" in e for e in check(good.replace("## What Changed", "## Summary"), tpl)),
           "missing section accepted")
    # the template has no Checklist; a body that still carries one is an extra section, and passes
    expect(check(good + "\n## Checklist\n- [ ] item one\n- [x] item two\n", tpl) == [],
           "leftover Checklist section rejected")
    # Linked Issues: a keyword link or every bold label of one kind, read from the section's comment
    ltpl = ("## Linked Issues\n<!--\n  (A) `Fixes #123` or `Refs #123`.\n"
            "  Bug:  **What happened?**  **Expected**\n  Feature: **Problem**  **Change**\n-->\n\n-\n")
    for ok in ("Fixes #12", "refs #3 and #4", "Refs https://github.com/open-astro/AlpacaBridge/pull/7",
               "Fixes open-astro/AlpacaBridge#12",
               "**What happened?**\nIt hangs.\n**Expected**\nIt returns.",
               "**Problem** no way to X\n**Change** add Y"):
        expect(check("## Linked Issues\n%s\n" % ok, ltpl) == [], "linked issue %r rejected: %r" % (ok, check("## Linked Issues\n%s\n" % ok, ltpl)))
    for bad in ("Part of #2877.", "See #12", "Closes #9", "Fixes the hang", "Refs https://example.com/issues/1",
                "Fixes someone/fork#12", "Fixes open-astro/AlpacaBridge#",
                "**What happened?**\nIt hangs.\n**Expected**\n-", "**Problem** no way\n**Expected** x"):
        expect(any("links no issue" in e for e in check("## Linked Issues\n%s\n" % bad, ltpl)), "linked issue %r accepted" % bad)
    expect(any("write 'Refs #N'" in e for e in check("## Linked Issues\nPart of #2877.\n", ltpl)),
           "'Part of #N' error does not say to write Refs #N")
    expect(check("## Other\nPart of #1\n", "## Other\n\n-\n") == [], "link rule applied to a section without keywords")
    # Verification: a fenced block or an inline command, not prose
    vtpl = "## Verification\n<!-- give commands -->\n\n-\n"
    for ok in ("```\n$ ctest -R x\n100% passed\n```", "Ran `python3 scripts/x.py --self-test`: OK.", "- `node --test web/` passed"):
        expect(check("## Verification\n%s\n" % ok, vtpl) == [], "verification %r rejected" % ok)
    for bad in ("The full preflight passed.", "Covered `ioptron.cpp` 81/81 lines.", "```\n```\nAll passed.",
                "<!-- `ctest -R x` -->All passed.", "| `a.py` | `b.py` |", "Changed `a.py` and `b.py`; all passed."):
        expect(any("has no command" in e for e in check("## Verification\n%s\n" % bad, vtpl)), "verification %r accepted" % bad)
    fenced = good.replace("## What Changed\n- `a.py`: did a thing\n", "## Other\n```\n## What Changed\n```\n")
    expect(any("missing" in e and "What Changed" in e for e in check(fenced, tpl)), "heading inside a fence counted")
    expect(any("empty" in e for e in check("", tpl)), "empty body accepted")
    choice_tpl = "## Linked Issues or Issue Description\n\n-\n"
    for heading in ("Linked Issues or Issue Description", "Issue Description", "Linked Issues"):
        expect(check("## %s\nCloses #1\n" % heading, choice_tpl) == [], "choice heading '%s' rejected" % heading)
    expect(any("missing" in e for e in check("## Issues\nCloses #1\n", choice_tpl)), "other heading accepted for a choice")
    # the real template: unfilled fails, the #857-style Summary/Validation body fails
    expect(len(check(real, real)) >= 6, "unfilled real template: %r" % check(real, real))
    expect("## checklist" not in real.lower(), "the real template has a Checklist section again")
    filled = "\n".join(
        "## %s\n%s\n" % (title, {"verification": "```\n$ ctest -R x\n```",
                                  "linked issues or issue description": "Closes #1"}.get(key, "Real text."))
        for key, title, _ in sections(real))
    expect(check(filled, real) == [], "filled real template with no Checklist rejected: %r" % check(filled, real))
    expect(check(filled + "\n## Checklist\n- [x] old item\n", real) == [],
           "filled real template with a leftover Checklist rejected: %r" % check(filled + "\n## Checklist\n- [x] old item\n", real))
    # Falsified by: required; "None" needs a reason, a real case line passes
    expect(any("missing" in e and "Falsified by" in e for e in check(
        "\n".join("## %s\n%s\n" % (t, b) for t, b in re.findall(r"## (.+)\n(.*)\n", filled) if t != "Falsified by"), real)),
        "body without a Falsified by section accepted")
    def with_falsified(text, heading="Falsified by"):
        return re.sub(r"## Falsified by\nReal text\.\n", lambda _: "## %s\n%s\n" % (heading, text), filled)
    for bad in ("- None", "None", "None.", "- none:", "* None -", "- None: docs"):
        expect(any("Falsified by" in e and "reason" in e for e in check(with_falsified(bad), real)),
               "Falsified by %r accepted" % bad)
    expect(any("Falsified by" in e for e in check(with_falsified("-"), real)), "Falsified by '-' accepted")
    for ok in ("- None: docs-only change", "None: CI-only, the self-tests cover it",
               '- "Gemini focuser - move beyond max_step throws InvalidValue": '
               "AlpacaCore/src/vendors/gemini/gemini_focuser_driver.cpp:212 delete the range check"):
        expect(check(with_falsified(ok), real) == [], "Falsified by %r rejected: %r" % (ok, check(with_falsified(ok), real)))
    expect(check(with_falsified("- None: docs-only change", "Falsified by:"), real) == [],
           "'## Falsified by:' heading (the colon form check_falsified_by.py accepts) rejected")
    old_style = "Closes #1.\n\n## Summary\n- x\n\n## Validation\n- y\n\n## Falsified by:\n- z\n"
    expect(len(check(old_style, real)) >= 6, "Summary/Validation body accepted: %r" % check(old_style, real))

    for f in failures:
        print("SELF-TEST FAIL: %s" % f, file=sys.stderr)
    print("check_pr_template self-test %s." % ("FAILED" if failures else "OK"))
    return 1 if failures else 0


if __name__ == "__main__":
    if sys.argv[1:] == ["--self-test"]:
        sys.exit(self_test())
    sys.exit(main(sys.argv[1:]))
