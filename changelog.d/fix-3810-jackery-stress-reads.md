### Fixed

- **Tests: the Jackery switch link-drop stress case no longer fails on an idle machine**, issue #3810. Its fake-clock ticker ran ahead of the poll, so the 30 s loss bound took the link down before almost every reply and no good battery reading landed. In that case the ticker now waits for a status query after two unanswered 5 s steps, so the losses come from the simulated Bluetooth drops. The SafetyMonitor case, which needs a loss, keeps the free-running ticker. Test-only; no driver change.
