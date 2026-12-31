<!-- Write all pull request text in Simplified Technical English (ASD-STE100): short sentences, one instruction per sentence, simple approved vocabulary, and the active voice. -->

## Thinking Path

<!--
  Required. Trace your reasoning from the top of the project down to this
  change: what AlpacaBridge is, the subsystem, driver or device involved,
  the problem, why it matters, what this pull request does, and the benefit.
  Use blockquote style. Aim for 5-8 steps.
-->

> - AlpacaBridge is the open source server that runs native ASCOM Alpaca drivers on a single-board computer at the telescope
> - [Which subsystem, driver or device is involved]
> - [What problem or gap exists]
> - [Why it needs to be addressed]
> - This pull request ...
> - The benefit is ...

## Linked Issues or Issue Description

<!--
  Required. Pick ONE of the two paths below.

  (A) Issue exists: link it with `Fixes #123`, `Closes #123`, `Resolves #123`
      or `Refs #123` ("Part of #123" is not a link).
      Link duplicates and closely related issues and pull requests too, with
      a short note on why each is related.

  (B) No issue exists: describe the problem here. Keep these bold labels,
      each alone on its own line, with real content under each:
        Bug:     **What happened?**  **Expected behavior**  **Steps to reproduce**
        Feature: **Problem**  **Proposed change**  **Alternatives considered**
      (the equivalent of the fields in .github/ISSUE_TEMPLATE/bug_report.md
      and feature_request.md).

  Only reference PUBLIC GitHub issues and pull requests (`#NNN` or
  github.com/open-astro/AlpacaBridge URLs). No private tracker ids, internal
  links, or localhost/LAN addresses: other contributors cannot open them.
-->

-

## What Changed

<!-- Bullet list of concrete changes. One bullet per logical unit. Name the file or component first (driver, AlpacaHTTP router, web UI, tests, docs, CI). -->

-

## Falsified by

<!--
  Required. One line for each test case this pull request adds or renames,
  with the one production-code change that makes the case fail:
    - "<case name>": <path>:<line> <change>
  <path> is production code (AlpacaCore/src|include, AlpacaHTTP/src|include|web).
  <change> has at least 3 words. scripts/check_falsified_by.py checks each line.
  When the pull request adds or renames no test case, write one line with the
  reason, for example "- None: docs-only change" or "- None: refactor, the
  existing cases cover it". A bare "None" is not enough.
-->

-

## Decision records

<!--
  Required. Name, by number, every decision record in docs/decisions/ this
  pull request implements, changes or adopts (for example "0005: adds the
  ZWO telescope Adoption row"), or write "None". Adoption rows live in
  docs/adoption/ and need no authorization. A PR that edits a record
  must name it here (decision-records job), and a collaborator must comment
  `ADR authorized <head sha>` before anyone queues it. That is a convention:
  no ruleset requires the status. The authorization holds until a push
  changes one of the PR's record files again.
-->

-

## Verification

<!--
  How can a reviewer confirm this works? Give the exact commands and their
  results: the RED run of each new test before the fix, the GREEN run after
  it (`ctest -R <tests>`, count of passed tests), the build, format and lint
  checks. Name each check you did not run locally and what covers it (for
  example: whole ctest suite, sanitizers, arm64 build -> pull request CI).
  Hardware: name the device, firmware and platform, or say "not tested on
  hardware". Driver pull requests: name the vendor and device model, give
  the unit-test case and assertion counts (testing rules: at least 8 cases and
  30 assertions per driver), the ConformU result and the report path
  (AlpacaCore/conformu/<Vendor>/<Model>/<arch>/).
  Web UI changes: add a Before / After screenshot table.
-->

-

## Risks

<!--
  What could go wrong? Mention behavior changes visible to clients, config or
  settings migration, hardware safety (slews, parking, cooler, motion limits),
  breaking changes, or "Low risk" if it is genuinely minor.
-->

-

## Model Used

<!--
  Required. Name the AI model used to produce or assist with this change:
  provider and model name, exact model ID, context window if relevant,
  reasoning mode, and tools (shell, file edits, test runs).
  If no AI model was used, write "None - human-authored".
-->

-
