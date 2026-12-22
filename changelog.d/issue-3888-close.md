### Changed (docs)

- **Test-seam fields finished**, issue #3888: every driver with callback hooks or thread-factory seams now keeps them as fields of one struct, so the testing rule and the architecture table no longer list drivers as pending. Two Celestron mutation baseline reasons use the hook's new name.
