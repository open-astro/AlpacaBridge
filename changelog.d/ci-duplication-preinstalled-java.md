### Fixed (tooling)

- **The duplication check no longer downloads Java.** The CI job runs PMD on the Java that the runner image ships. Before, `actions/setup-java` asked `api.adoptium.net` for the release on every run, so the job failed on every PR while that service was offline.
