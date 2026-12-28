### Fixed
- **Mount status reads report a link fault before a stored motion failure** (AlpacaCore, issue #4195). This applies to `AtHome` on Celestron NexStar, OnStep and Rainbow Astro, `AtPark` on OnStep and Rainbow Astro, and `IsPulseGuiding` on Rainbow Astro. The stored failure returns when communication resumes.
