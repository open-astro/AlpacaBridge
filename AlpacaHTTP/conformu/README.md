# ConformU Test Results

This folder contains ConformU test results for AlpacaHTTP protocol verification.

## Overview

ConformU (ASCOM Universal Device Conformance Checker) is used to verify that AlpacaHTTP correctly implements the ASCOM Alpaca HTTP/REST protocol specification. These tests verify that the HTTP endpoints, request/response formats, and protocol behavior comply with the ASCOM Alpaca API specification.

## Structure

Test results are organized by device type and test run:
- Each test file contains ConformU protocol verification output for a specific device type
- Test files typically include:
  - `Fake/*-protocol.txt` - Detailed test execution log showing protocol compliance
  - Protocol verification results for HTTP endpoints, request/response formats, and error handling

## Where a report comes from

The `ConformU fake` workflow runs the protocol check (`conformu alpacaprotocol`) for every `run` row of
`scripts/conformu_fake_runs.tsv`, with the pinned ConformU on arm64 (issue #3992). Its artifact for a row,
`conformu-fake-<row>`, holds the protocol report beside the conformance report, in the file whose name ends in
`-protocol.txt`. To replace the report in this folder, take that file from a run of the workflow and commit it unchanged as
`AlpacaHTTP/conformu/Fake/<its name>`: its first line says it ran against a test double, and
`scripts/check_conformu_reports.py` requires that line in a `Fake` folder. A report made on another platform does not
belong here. `.claude/commands/conformu.md` says how to run the check by hand.

## Current Test Results

- **Telescope** - `Fake/Fake-Linux-arm64-protocol.txt`: the Sky-Watcher driver against its fake mount, ConformU 4.6.0-rc.1, 2026-12-23 UTC (workflow run 51384283420)

## Notes

- All HTTP endpoints must pass ConformU protocol verification before being considered compliant
- Protocol verification tests the HTTP/REST layer, not the underlying driver implementation
- Test results are generated using the ConformU version that `.github/workflows/conformu-fake.yml` pins
- Tests verify:
  - HTTP endpoint URLs and methods (GET, PUT, POST)
  - Request/response JSON format compliance
  - Error response format and error codes
  - Parameter ordering and handling
  - Protocol version compatibility
- For more information about ConformU, see the [ASCOM ConformU documentation](https://ascom-standards.org/)

