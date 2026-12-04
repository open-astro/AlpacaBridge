### Changed (tests)

- **Three connect and cover windows are covered on every run, not only by the stress storms** (AlpacaCore tests, issue #2942): a Disconnect that lands while a ToupTek AFW's synchronous connect waits in its homing poll, an Astroasis protocol wrapper member called while not connected, and a Gemini Flat Panel Pro HaltCover while a cover move is in flight each get a dedicated case on the fake clock or a hold gate, so their lines no longer switch between CI coverage runs of the same source.
